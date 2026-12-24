#include "star6e_video.h"
#include "star6e_audio.h"

#include "output_socket.h"
#include "rtp_session.h"
#include "timing.h"

#include <dlfcn.h>
#include <stdio.h>
#include <string.h>

/* The sidecar contract wants capture_us on CLOCK_MONOTONIC.  The MI PTS of
 * an encoded pack is on the MI_SYS timebase, which need not be: map it with
 * an offset sampled against MI_SYS_GetCurPts() (as cv610_capture_us_from_pts
 * does with its SDK), re-sampled every 10 s so a slow drift between the two
 * clocks cannot grow.  MI_SYS_GetCurPts is looked up at run time: the host
 * tests have no MI library, and there the raw PTS is used if it is within a
 * second of CLOCK_MONOTONIC (the clocks are then the same), else 0, the
 * contract's "not available", rather than a time on the wrong base. */
typedef int (*star6e_get_cur_pts_fn)(unsigned long long *);

/* The AE's current shutter, for the sidecar's early FRAME (the latency
 * figure adds half of it: the light of row 0 is on average that much older
 * than its capture).  MI_ISP_AE_QueryExposureInfo, looked up at run time as
 * MI_SYS_GetCurPts is (none on the host: 0, "not known"); its struct is
 * star6e_controls.c's AeExpoInfo_t, of which only the long exposure's
 * shutter is read: two ints, then FNx10, sensor gain, ISP gain, US. */
typedef int (*star6e_ae_query_fn)(uint32_t, void *);

static uint32_t star6e_ae_shutter_us(void)
{
	static int looked;
	static star6e_ae_query_fn query;
	union { uint32_t w[256]; uint8_t b[1024]; } info;

	if (!looked) {
		void *isp = dlopen("libmi_isp.so", RTLD_NOW);

		looked = 1;
		if (isp)
			query = (star6e_ae_query_fn)dlsym(isp, "MI_ISP_AE_QueryExposureInfo");
	}
	if (!query)
		return 0;
	memset(&info, 0, sizeof(info));
	if (query(0, &info) != 0)
		return 0;
	return info.w[5] < 1000000 ? info.w[5] : 0;
}

static uint64_t star6e_capture_us_from_pts(uint64_t pts)
{
	static int looked;
	static star6e_get_cur_pts_fn get_cur_pts;
	static int64_t offset;
	static uint64_t sampled_us;
	uint64_t now = wb_monotonic_us();
	int64_t mono;

	if (!pts)
		return 0;
	if (!looked) {
		/* already loaded by star6e_mi.c: this only takes a reference */
		void *sys = dlopen("libmi_sys.so", RTLD_NOW);

		looked = 1;
		if (sys)
			get_cur_pts = (star6e_get_cur_pts_fn)dlsym(sys, "MI_SYS_GetCurPts");
	}
	if (get_cur_pts && (!sampled_us || now - sampled_us > 10000000ULL)) {
		unsigned long long cur = 0;
		uint64_t before = wb_monotonic_us();

		if (get_cur_pts(&cur) == 0 && cur) {
			uint64_t after = wb_monotonic_us();

			offset = (int64_t)(before + (after - before) / 2) - (int64_t)cur;
			sampled_us = after;
		}
	}
	if (sampled_us)
		mono = (int64_t)pts + offset;
	else if ((int64_t)(now - pts) > -1000000 && (int64_t)(now - pts) < 1000000)
		mono = (int64_t)pts;
	else
		return 0;
	return mono > 0 && (uint64_t)mono <= now ? (uint64_t)mono : 0;
}

typedef struct {
	RtpPacketizerState *rtp;
	uint32_t frame_ticks;
	H26xParamSets *params;
	size_t max_payload;
	Star6eHevcRtpStats *stats;
} Star6eRtpFrameContext;

static size_t send_frame_output_rtp(Star6eOutput *output,
	const MI_VENC_Stream_t *stream, void *opaque)
{
	Star6eRtpFrameContext *ctx = opaque;

	if (!ctx)
		return 0;

	return star6e_hevc_rtp_send_frame(stream, output, ctx->rtp,
		ctx->frame_ticks, ctx->params, ctx->max_payload, ctx->stats);
}

void star6e_video_reset(Star6eVideoState *state)
{
	if (!state)
		return;

	rtp_sidecar_sender_close(&state->sidecar);
	memset(state, 0, sizeof(*state));
}

void star6e_video_init(Star6eVideoState *state, const VencConfig *vcfg,
	uint32_t sensor_framerate, uint16_t sidecar_port)
{
	RtpSessionState session;

	if (!state || !vcfg)
		return;

	/* Defensive: callers normally go through star6e_video_reset first,
	 * but the dual-stream init path at star6e_runtime.c calls us on a
	 * struct that may already hold an open sidecar fd from a previous
	 * lifecycle.  Closing here is a no-op on a freshly-zeroed struct
	 * (sender_close skips fd <= 0) and avoids leaking the previous fd
	 * across the upcoming memset. */
	rtp_sidecar_sender_close(&state->sidecar);
	memset(state, 0, sizeof(*state));
	state->sensor_framerate = sensor_framerate;
	state->rtp_payload_size = vcfg->outgoing.max_payload_size;

	rtp_session_init(&session, rtp_session_payload_type(PT_H265),
		sensor_framerate);
	state->rtp_state.seq = session.seq;
	state->rtp_state.timestamp = session.timestamp;
	state->rtp_state.ssrc = session.ssrc;
	state->rtp_state.payload_type = session.payload_type;
	state->rtp_frame_ticks = session.frame_ticks;

	if (vcfg->system.verbose) {
		struct timespec now;

		clock_gettime(CLOCK_MONOTONIC, &now);
		stream_metrics_start(&state->verbose_metrics, &now);
	}

	rtp_sidecar_sender_init(&state->sidecar, sidecar_port);
}

size_t star6e_video_send_frame(Star6eVideoState *state,
	Star6eOutput *output, const MI_VENC_Stream_t *stream,
	int output_enabled, int verbose_enabled,
	const RtpSidecarEncInfo *enc_info,
	const void *detect_blob, uint16_t detect_len)
{
	size_t total_bytes = 0;
	Star6eHevcRtpStats frame_packetizer = {0};

	if (!state || !output || !stream)
		return 0;

	state->frame_counter++;

	if (output_enabled) {
		const uint16_t payload =
			__atomic_load_n(&output->fec.on, __ATOMIC_RELAXED) ?
			venc_fec_payload_size(state->rtp_payload_size,
				state->slice_avg) : state->rtp_payload_size;
		Star6eRtpFrameContext rtp_frame = {
			.rtp = &state->rtp_state,
			.frame_ticks = __atomic_load_n(&state->rtp_frame_ticks,
				__ATOMIC_RELAXED), /* live fps rewrites it */
			.params = &state->param_sets,
			.max_payload = payload,
			.stats = &frame_packetizer, /* slice sizes, every frame */
		};

		/* The sidecar socket is polled every frame it exists -- that
		 * is how SUBSCRIBE datagrams arrive -- but the timestamp
		 * snapshot and the send only run for a live subscriber, as on
		 * Maruko and CV610.  The ENC_INFO frames_since_idr counter is
		 * advanced by the caller every frame, outside this gate. */
		int sidecar_active = 0;

		uint32_t frame_rtp_ts = 0;
		uint16_t seq_before = 0;
		uint64_t ready_us = 0;
		uint64_t capture_us = 0;

		rtp_sidecar_poll(&state->sidecar);
		sidecar_active = rtp_sidecar_is_subscribed(&state->sidecar);
		if (sidecar_active) {
			static uint64_t ae_at;
			uint64_t t = wb_monotonic_us();

			if (t - ae_at >= 500000) { /* the shutter moves slowly */
				ae_at = t;
				rtp_sidecar_set_sensor(&state->sidecar,
					star6e_ae_shutter_us(), 0);
			}
			frame_rtp_ts = state->rtp_state.timestamp;
			seq_before = state->rtp_state.seq;
			ready_us = wb_monotonic_us();
			capture_us = (stream->count > 0 && stream->packet)
				? star6e_capture_us_from_pts(
					stream->packet[0].timestamp) : 0;
			/* to a ground that shows slices as they come: the
			 * times before the first packet of this frame */
			rtp_sidecar_send_pre(&state->sidecar,
				state->rtp_state.ssrc, frame_rtp_ts,
				seq_before, capture_us, ready_us);
		}

		total_bytes = star6e_output_send_frame(output, stream,
			send_frame_output_rtp, &rtp_frame);
		if (frame_packetizer.rtp_packets) /* not frame-shm, dropped AU */
			__atomic_store_n(&state->payload_used, payload,
				__ATOMIC_RELAXED);
		state->slice_avg = venc_fec_slice_avg(state->slice_avg,
			frame_packetizer.slices, frame_packetizer.slice_bytes);

		if (sidecar_active) {
			RtpSidecarTransportInfo tinfo;
			/* Read the cache star6e_output_observe_pressure() filled
			 * at the top of the frame (output->pressure.last_*): one
			 * SIOCOUTQ ioctl / ring-fill load per frame, not two. */
			const RtpSidecarTransportInfo *tinfo_ptr =
				venc_pressure_transport_info(&output->pressure,
					output->frame_ring, output->transport,
					output->socket_handle, &tinfo);

			rtp_sidecar_send_frame_detect(&state->sidecar,
				state->rtp_state.ssrc, frame_rtp_ts,
				seq_before,
				(uint16_t)(state->rtp_state.seq - seq_before),
				capture_us, ready_us, enc_info, tinfo_ptr,
				detect_blob, detect_len);
		}
	}

	if (!verbose_enabled)
		return total_bytes;

	stream_metrics_record_frame(&state->verbose_metrics, total_bytes);
	state->verbose_packetizer_interval.total_nals += frame_packetizer.total_nals;
	state->verbose_packetizer_interval.single_packets += frame_packetizer.single_packets;
	state->verbose_packetizer_interval.fu_packets += frame_packetizer.fu_packets;
	state->verbose_packetizer_interval.rtp_packets += frame_packetizer.rtp_packets;
	state->verbose_packetizer_interval.rtp_payload_bytes += frame_packetizer.rtp_payload_bytes;

	{
		StreamMetricsSample sample;
		struct timespec verbose_ts_now;

		clock_gettime(CLOCK_MONOTONIC, &verbose_ts_now);
		if (stream_metrics_sample(&state->verbose_metrics, &verbose_ts_now,
		    &sample)) {
			int ofd = stdout_filter_real_fd();
			dprintf(ofd, "[verbose] %lds | %u fps | %u kbps | frame %u | avg %u B/frame | %u packs\n",
				sample.uptime_s, sample.fps, sample.kbps,
				state->frame_counter, sample.avg_bytes, stream->count);
			{
				unsigned int avg_rtp_payload =
					state->verbose_packetizer_interval.rtp_packets > 0
					? (unsigned int)(state->verbose_packetizer_interval.rtp_payload_bytes /
						state->verbose_packetizer_interval.rtp_packets) : 0;

				dprintf(ofd, "[pktzr] nals %u | rtp %u | fill %u B | single %u | fu %u\n",
					state->verbose_packetizer_interval.total_nals,
					state->verbose_packetizer_interval.rtp_packets,
					avg_rtp_payload,
					state->verbose_packetizer_interval.single_packets,
					state->verbose_packetizer_interval.fu_packets);
			}
			{
				uint32_t errs = star6e_output_drain_send_errors(
					(Star6eOutput *)output);
				if (errs > 0)
					dprintf(ofd, "[net] %u send errors\n",
						errs);
			}
			memset(&state->verbose_packetizer_interval, 0,
				sizeof(state->verbose_packetizer_interval));
		}
	}

	return total_bytes;
}
