
#include "encoder/KIPRnet.hpp"

#include "post_processing_stages/object_detect.hpp"
#include "image/image.hpp"

#include <opencv4/opencv2/core/core.hpp>
#include <opencv4/opencv2/highgui/highgui.hpp>
#include <opencv4/opencv2/imgproc/imgproc.hpp>
#include <opencv4/opencv2/opencv.hpp>

#include <chrono>

extern "C"
{
#include "libavcodec/avcodec.h"
#include "libavformat/avformat.h"
#include "libavutil/avutil.h"
#include "libswscale/swscale.h"
#include <libavutil/imgutils.h>
}

#include "PracticalSocket.hpp"

using namespace std;

/*debug */void HexDump(const void* mem, unsigned int size);

KIPRnet::KIPRnet() : abort_video_(false)
{
	video_thread_ = std::thread(&KIPRnet::videoThread, this);
	video_thread_send = std::thread(&KIPRnet::videoThread_send, this);

	header_count = 0;

	LOG(1, "KIPRnet init completed");
}

KIPRnet::~KIPRnet()
{
	LOG(1, "KIPRnet - ~KIPRnet called");
	abort_video_ = true;
	video_thread_.join();
	video_thread_send.join();
}

bool KIPRnet::KIPRencode(CompletedRequestPtr &completed_request, Stream *stream)
{
	StreamInfo info = GetStreamInfo(stream);
	FrameBuffer *buffer = completed_request->buffers[stream];
	BufferReadSync r(this, buffer);
	libcamera::Span span = r.Get()[0];
	uint8_t *mem = span.data();
	if (!buffer || !mem)
		throw std::runtime_error("no buffer to encode");
	auto ts = completed_request->metadata.get(controls::SensorTimestamp);
	int64_t timestamp_ns = ts ? *ts : buffer->metadata().timestamp;

	/* get detected objects */

        std::vector<Detection> detections;

        completed_request->post_process_metadata.Get("object_detect.results", detections);

	int object_count = detections.size();

	header_buf * header_buff = new header_buf;
	header_buff->length = (2 * sizeof(int)) + (object_count * sizeof(object_detection) + sizeof(uint16_t));
	header_buff->buffer = new char[header_buff->length];

	header_count++;
	header_buff->header_seq = header_count;

	LOG(1, "KIPRencode - objects found: " << object_count << " Header size: " << header_buff->length << " header_seq: " << header_count );

	memcpy( &header_buff->buffer[sizeof(int)], &object_count, sizeof(int));

	object_detection * object_struct;

	int count = 0;

        for (auto &detection : detections)
        {
		object_struct = (object_detection *) &header_buff->buffer[2*sizeof(int) + (count * sizeof(object_detection))];

		object_struct->category = detection.category;
		object_struct->confidence = detection.confidence;
		object_struct->box.x = detection.box.x;
		object_struct->box.width = detection.box.width;
		object_struct->box.y = detection.box.y;
		object_struct->box.height = detection.box.height;

                LOG(2, "KIPRencode detection list: " << detection.toString());
		int name_size = detection.name.size();
		if(name_size > MAX_NAME_LEN)
			name_size = MAX_NAME_LEN;

		memcpy(&object_struct->name, detection.name.c_str(), detection.name.size());
		object_struct->name_len = name_size;

		count++;
        }
	EncodeBuffer(buffer->planes()[0].fd.get(), span.size(), mem, info, timestamp_ns / 1000, header_buff);

	// Tell our caller that encoding is underway.
	return true;
}

/* used frame by the sw detect emech */
#define FRAME_HEIGHT 480
#define FRAME_WIDTH 640
#define FRAME_INTERVAL (1000 / 30) 
#define PACK_SIZE 4096 //udp pack size; note that OSX limits < 8100 bytes
#define ENCODE_QUALITY 95

void KIPRnet::EncodeBuffer(int fd, size_t size, const uint8_t *mem, StreamInfo const info, int64_t timestamp_us, header_buf* header_buf)
{
	AI_Frame * frame = new AI_Frame{info, mem, header_buf, timestamp_us, FRAME_WIDTH, FRAME_HEIGHT};

	std::unique_lock<std::mutex> lock(video_mutex_);
	while(!frame_queue_.empty())
	{	
		AI_Frame * frameAV = frame_queue_.front();
		frame_queue_.pop();
		delete frameAV;
	}
	frame_queue_.push(frame);
	lock.unlock();
}

/* used frame by the sw detect emech */
#define FRAME_HEIGHT 480
#define FRAME_WIDTH 640
#define FRAME_INTERVAL (1000 / 30)
#define PACK_SIZE 4096 //udp pack size; note that OSX limits < 8100 bytes
#define ENCODE_QUALITY 95

// Fast byte-by-byte CRC calculation using the lookup table
uint16_t KIPRnet::compute_crc16_fast(const uint8_t* data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; ++i) {
        uint8_t index = static_cast<uint8_t>((crc >> 8) ^ data[i]);
        crc = static_cast<uint16_t>((crc << 8) ^ CRC16_TABLE[index]);
    }
    return crc;
}

void KIPRnet::videoThread()
{
	struct AI_Frame * frameAV = nullptr;

	while (true)
	{
		// Must check the abort first, to allow items in the output
		// queue to have a callback.
		while(true)
		{
			 std::unique_lock<std::mutex> lock(video_mutex_);
			if (abort_video_ && frame_queue_.empty())
			{
				LOG_ERROR("Abort video and frame queue empty");
				lock.unlock();
				goto done;
			}

			if (!frame_queue_.empty())
			{
				frameAV = frame_queue_.front();
				frame_queue_.pop();
				if(abort_video_)
				{
					delete frameAV;
					lock.unlock();
					goto done;
				}
				lock.unlock();
				break;
			}
			lock.unlock();
			std::this_thread::yield();
		}

		uint8_t *jpeg_buffer = NULL;
		jpeg_mem_len_t jpeg_len = 0;

		YUV_to_JPEG_t(frameAV->mem, frameAV->info, frameAV->width, frameAV->height,
			ENCODE_QUALITY, /*restart*/ 0, jpeg_buffer, jpeg_len);

		/*send to videoThread_send*/

		Video_Send * send_frame = new Video_Send(/*frameAV, jpeg_buffer, jpeg_len*/);

		send_frame->frameAV = frameAV;
		send_frame->jpeg_buffer = jpeg_buffer;
		send_frame->jpeg_size = jpeg_len;
		send_frame->CRC = compute_crc16_fast(send_frame->jpeg_buffer, send_frame->jpeg_size);

		std::unique_lock<std::mutex> lock_send(video_mutex_send);
		while(!frame_queue_send.empty())
		{ 
			Video_Send * frameAV = frame_queue_send.front();
			frame_queue_send.pop();
			delete frameAV;
		}
		frame_queue_send.push(send_frame);
		lock_send.unlock();
	}
done:
	LOG(2, "VideoThread Done");
	deinitOutput();
}

void KIPRnet::videoThread_send()
{
	struct Video_Send * VideoSend = nullptr;
	UDPSocket sock;

	while(true)
	{

	/*receive from videoThread */

		while(true)
		{
			std::unique_lock<std::mutex> lock(video_mutex_send);
			// Must check the abort first, to allow items in the output
			// queue to have a callback.
			if (abort_video_ && frame_queue_send.empty())
			{
				LOG_ERROR("Abort video and frame queue empty");
				lock.unlock();
				goto done;
			}

			if (!frame_queue_send.empty())
			{
				VideoSend = frame_queue_send.front();
				frame_queue_send.pop();
				if(abort_video_)
				{
					delete VideoSend;
					lock.unlock();
					goto done;
				}
			lock.unlock();
			break;
			}
			lock.unlock();
			std::this_thread::yield();
		}

		int total_pack = 1 + (VideoSend->jpeg_size - 1) / PACK_SIZE;

		int object_count;
		memcpy(&object_count, VideoSend->frameAV->header_buf->buffer + sizeof(int), sizeof(int));
		memcpy(VideoSend->frameAV->header_buf->buffer, &VideoSend->jpeg_size, sizeof(int));
		memcpy(VideoSend->frameAV->header_buf->buffer + 2*sizeof(int) + (object_count * sizeof(object_detection)), &VideoSend->CRC, sizeof(VideoSend->CRC));
 
		sock.sendTo(VideoSend->frameAV->header_buf->buffer, VideoSend->frameAV->header_buf->length, "192.168.1.1", 9000);
 
/*DEBUG*/       //HexDump(&jpeg_buffer[0], 16);
		if (video_output == 1)
		{ 
			for (int i = 0; i < total_pack; i++)
			{
				int packet_size;
				packet_size = PACK_SIZE;

				sock.sendTo(&VideoSend->jpeg_buffer[i * PACK_SIZE], packet_size, "192.168.1.1", 9000);
			}
		}
		LOG(2, "***videoThread -frame sent " << total_pack << " object_count: " << object_count << " Header size: " << VideoSend->frameAV->header_buf->length << " jpeg_len: " << VideoSend->jpeg_size << " header_seq " << VideoSend->frameAV->header_buf->header_seq);
		delete VideoSend;
	}
done:
	LOG(1, "videoThread_send done");
}

void KIPRnet::deinitOutput()
{
	LOG(1, "deinitOutput called");
}

extern "C" void KIPRnet::releaseBuffer(void *opaque, uint8_t *data)
{
#ifdef NOTUSED
	LibAvEncoder *enc = static_cast<LibAvEncoder *>(opaque);

	enc->input_done_callback_(nullptr);

	// Pop the entry from the queue to release the AVDRMFrameDescriptor allocation
	std::scoped_lock<std::mutex> lock(enc->drm_queue_lock_);
	if (!enc->drm_frame_queue_.empty())
		enc->drm_frame_queue_.pop();
#endif
}
/*DEBUG remove for production */

void HexDump(const void* mem, unsigned int size) {
    // Cast the void pointer to an unsigned char pointer for byte-level access
    const unsigned char* p = reinterpret_cast<const unsigned char*>(mem);

    for (unsigned int i = 0; i < size; ++i) {
        // Print the byte in hexadecimal format, with a width of 2 and leading zeros
        std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<unsigned int>(p[i]) << " ";

        // Add a newline every 16 bytes for better readability
        if ((i + 1) % 16 == 0) {
            std::cout << std::endl;
        }
    }
    std::cout << std::dec << std::endl; // Reset to decimal output
}

