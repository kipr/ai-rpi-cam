

#pragma once

#include <array>
#include <cstdint>
#include <iostream>
#include <utility>
#include <vector>

#include "core/rpicam_app.hpp"
#include "core/rpicam_encoder.hpp"

#include "core/stream_info.hpp"
#include "core/video_options.hpp"

extern "C"
{
#include "libavcodec/avcodec.h"
#include "libavcodec/codec_desc.h"
#include "libavdevice/avdevice.h"
#include "libavformat/avformat.h"
#include "libavutil/audio_fifo.h"
#include "libavutil/hwcontext.h"
#include "libavutil/hwcontext_drm.h"
#include "libavutil/imgutils.h"
#include "libavutil/timestamp.h"
#include "libavutil/version.h"
#include "libswresample/swresample.h"
}

typedef size_t jpeg_mem_len_t;

// Generate the 256-entry lookup table at compile time
static constexpr std::array<uint16_t, 256> generate_crc16_table()
{
	std::array<uint16_t, 256> table{};
	for (uint16_t i = 0; i < 256; ++i)
	{
		uint16_t crc = i << 8;
		for (int bit = 0; bit < 8; ++bit)
		{
			if (crc & 0x8000)
			{
				crc = (crc << 1) ^ 0x1021;
			}
			else
			{
				crc <<= 1;
			}
		}
		table[i] = crc;
	}
	return table;
}


class KIPRnet : public RPiCamEncoder
{
public:
	 KIPRnet();
	 ~KIPRnet();

	int set_video_output(int setting) {video_output = setting; return video_output;};
	bool KIPRencode(CompletedRequestPtr &completed_request, Stream *stream);
	int header_count;
	bool abort_video_;

	struct header_buf
	{
		int header_seq;
		char * buffer;
		int length;
		~header_buf()
		{
			if(buffer != nullptr)
				delete[] buffer;
		}
	};

	struct AI_Frame
	{
		StreamInfo const info;
		const uint8_t * mem;
		struct header_buf * header_buf;
		int64_t timestamp_us;
		int width;
		int height;

		~AI_Frame()
		{
			mem = nullptr;
			if(header_buf != nullptr)
				delete header_buf;
		}
	};

	struct Video_Send
	{
		struct AI_Frame * frameAV;
		uint8_t * jpeg_buffer;
		int jpeg_size;
		uint16_t CRC;

		~Video_Send()
		{
			if(frameAV != nullptr)
				delete frameAV;
			if(jpeg_buffer != nullptr)
				free(jpeg_buffer);
		}

	};

        void EncodeBuffer(int fd, size_t size, const uint8_t *mem, StreamInfo const info, int64_t timestamp_us, struct header_buf *);

private:

	void videoThread();
	void videoThread_send();

	void deinitOutput();

	std::thread video_thread_;
        std::thread video_thread_send;

	std::mutex  video_mutex_;
        std::mutex  video_mutex_send;

	std::queue<struct AI_Frame *> frame_queue_;
        std::queue<struct Video_Send *> frame_queue_send;

	std::condition_variable video_cv_;
	std::condition_variable video_cv_send;

	//bool abort_video_;
	uint64_t video_start_ts_;
        enum Context { Video = 0, AudioOut = 1, AudioIn = 2 };

	AVCodecContext *codec_ctx_[3];
        static void releaseBuffer(void *opaque, uint8_t *data);

	int video_output = 1;
	VideoOptions options_;

	// Generate the 256-entry lookup table at compile time

	static constexpr auto CRC16_TABLE = generate_crc16_table();

	uint16_t compute_crc16_fast(const uint8_t* data, size_t length);
};


#define MAX_NAME_LEN 16

struct object_detection
{
	int category;
	int name_len;
	char name[MAX_NAME_LEN];
	float confidence;
	struct box
	{
		float x;
		float width;
		float y;
		float height;
	} box;
};


