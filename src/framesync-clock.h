/******************************************************************************
	Copyright (C) 2016-2024 DistroAV <contact@distroav.org>

	This program is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License as published by
	the Free Software Foundation, either version 2 of the License, or
	(at your option) any later version.

	This program is distributed in the hope that it will be useful,
	but WITHOUT ANY WARRANTY; without even the implied warranty of
	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
	GNU General Public License for more details.

	You should have received a copy of the GNU General Public License
	along with this program; if not, see <https://www.gnu.org/licenses/>.
******************************************************************************/

#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdlib>

// All times are nanoseconds of the receiver's monotonic clock, os_gettime_ns().

// Says when to pull the next audio block from an NDI frame sync.
// The frame sync resamples audio to the rate at which it is pulled, so this has to be exactly real time.
class FrameSyncAudioClock {
public:
	static constexpr uint32_t BLOCK_FRAMES = 1024;
	// Timestamps are this much later than the time at which a block is due. OBS mixes every block in time then, even if
	// this thread was held up. One that comes too late would move all sound after it by 21 ms, for good.
	// More is of no use, NDI drops its queue if nothing is pulled for 45 ms. The Windows audio monitoring in libobs
	// holds back sound that is 75 ms ahead of the picture.
	static constexpr uint64_t MARGIN_NS = 50000000;
	// Further behind than MARGIN_NS (hidden, stalled) the clock starts over instead of catching up, at least this much
	// later: below 70 ms OBS appends the sound and ignores the jump of the timestamp.
	static constexpr uint64_t MIN_JUMP_NS = 71000000;
	// A frame sync returns silence if it has less than a block. Sound that is a little late is worth waiting for.
	static constexpr uint64_t WAIT_NS = 15000000;
	// After a loss of the sound a frame sync goes on with less than its usual queue of 50 ms and needs seconds to fill it,
	// so the sound is up to 40 ms early. After more blocks without sound than this it is left alone until it has enough.
	static constexpr int MAX_EMPTY_BLOCKS = 3;

	// queued_frames: framesync_audio_queue_depth(). Returns true if a block is due, and its timestamp.
	bool nextBlock(uint64_t now, uint32_t sample_rate, int queued_frames, uint64_t *timestamp)
	{
		if (!sample_rate)
			return false;

		uint64_t next = second_start + frames * NS_PER_SECOND / rate;
		if (sample_rate != rate || now > next + MARGIN_NS) {
			rate = sample_rate;
			frames = 0;
			second_start = next = std::max<uint64_t>(now, next + MIN_JUMP_NS);
		}
		if (now < next || (queued_frames < (int)BLOCK_FRAMES && now < next + WAIT_NS))
			return false;

		if (queued_frames < (int)BLOCK_FRAMES)
			empty_blocks++;
		else if (!refilling() || queued_frames >= (int)rate / 20)
			empty_blocks = 0;

		*timestamp = next + MARGIN_NS;
		frames += BLOCK_FRAMES;
		// Whole seconds are moved to second_start: no rounding error adds up and nothing overflows.
		if (frames >= rate) {
			frames -= rate;
			second_start += NS_PER_SECOND;
		}
		return true;
	}

	// True if silence is to be handed on instead of the next block from the frame sync
	bool refilling() const { return empty_blocks > MAX_EMPTY_BLOCKS; }

	// To be called after a block was handed on. If the one before is more than 2 s old, OBS mixes it at the current time
	// and not at its timestamp, and appends the next ones to it. Another jump puts them where they belong.
	void handedOn(uint64_t timestamp)
	{
		if (timestamp > last_timestamp + 2 * NS_PER_SECOND)
			second_start += MIN_JUMP_NS;
		last_timestamp = timestamp;
	}

private:
	static constexpr uint64_t NS_PER_SECOND = 1000000000;

	uint32_t rate = 1;
	uint64_t frames = 0; // since second_start
	uint64_t second_start = 0;
	uint64_t last_timestamp = 0; // of the last block handed on
	int empty_blocks = 0;        // in a row, or since then if refilling
};

// Says when to hand on the video frame of an NDI frame sync, and with which timestamp.
//
// OBS shows a frame at the first render tick after its timestamp, by a clock of its own for each source. That clock only
// advances at ticks with a frame waiting. Every tick without one shows all later frames late, for good. Therefore:
// - A frame is always waiting. If there is no new one in time, the last one is handed on again, as a frame sync does.
//   This also keeps the Windows audio monitoring going: process_audio_delay() in libobs holds back the sound of a source
//   whose clock stands still.
// - At the start, and if OBS's clock stood still nevertheless (hidden, this thread or OBS stalled), it is set to the time
//   of the render ticks.
// Start with a new object if OBS has dropped the waiting frames.
class FrameSyncVideoClock {
public:
	// Mean delay of the sound in the frame sync plus its margin, so sound and picture stay together.
	// Frames that arrive up to this much later than usual are still shown in time.
	static constexpr uint64_t DELAY_NS = 55000000 + FrameSyncAudioClock::MARGIN_NS;
	// Not called, or no render tick, for longer than this: hidden or stalled. OBS must not get 30 frames in this time.
	static constexpr uint64_t INTERRUPTED_NS = 100000000;
	static constexpr int64_t MAX_ERROR_NS = 100000000;
	// A single late frame says little about the usual arrival time, so it counts as no later than this.
	static constexpr int64_t MAX_LATE_NS = 10000000;
	// Frames that come later than MAX_ERROR_NS usually catch up after a stall. If they do not, that is the new normal.
	static constexpr uint64_t CATCH_UP_NS = 500000000;
	static constexpr int64_t MAX_STALL_NS = 5000000000;

	// new_frame: false if the frame sync repeats its last frame. sender_time is only used for the distance to the frame
	// before, spacing (from the sender's frame rate) replaces it for senders that do not count the time.
	// tick: time of the last render tick, interval: time between two ticks, delay: DELAY_NS, or 0 if OBS shows frames at
	// once. Returns true if the current frame is to be handed on now.
	bool nextFrame(bool new_frame, uint64_t sender_time, uint64_t spacing, uint64_t now, uint64_t tick,
		       uint64_t interval, uint64_t delay, uint64_t *timestamp)
	{
		if (now > last_call + INTERRUPTED_NS)
			state = STOPPED;
		last_call = now;
		if (now > tick + interval + INTERRUPTED_NS) {
			// OBS does not render. With 30 frames waiting it would drop them all and reset its clock.
			state = STOPPED;
			return false;
		}
		// OBS took the last frame and found none at the tick after that
		if (state == RUNNING && last_timestamp + interval < tick)
			state = STOPPED;

		if (new_frame) {
			schedule(sender_time, spacing, now);
			current = true;
		}
		if (!current)
			return false;

		if (state == STOPPED) {
			if (tick < last_timestamp + 2 * interval)
				return false; // OBS may not have taken the last frame yet
			// 0 makes OBS set its clock to the timestamp of the frame after it ...
			*timestamp = 0;
			state = RESET;
			return true;
		}
		if (state == RESET) {
			last_timestamp = round(tick + SET_TICKS * interval + skipped);
			*timestamp = last_timestamp;
			ticks = 0;
			state = SET;
			return true;
		}
		if (state == SET) {
			// ... where it stands still after OBS took both. Not right after a tick, OBS may not have looked yet.
			ticks += tick != last_tick;
			last_tick = tick;
			if (ticks < SET_TICKS || now < tick + interval / 4)
				return false;
			behind = (int64_t)(tick - last_timestamp);
			if (std::abs(behind) > (int64_t)interval && ++set_attempts < MAX_SET_ATTEMPTS) {
				// OBS skipped ticks, as it does while it starts. Next time expect as many.
				skipped += behind;
				state = STOPPED;
				return false;
			}
			skipped = 0;
			set_attempts = 0;
			last_timestamp = tick - 1;
			state = RUNNING;
		}

		empty = last_timestamp < tick;
		if (!new_frame && !empty)
			return false;
		last_timestamp = std::max<uint64_t>(tick, last_timestamp) + NDI_TIME_NS;
		if (new_frame)
			last_timestamp = std::max<uint64_t>(last_timestamp, frame_timestamp + delay);
		*timestamp = round(last_timestamp - behind);
		last_timestamp = *timestamp + behind;
		last_tick = tick;
		return true;
	}

	// To be called after a frame was handed on, with the time of the last render tick
	void handedOn(uint64_t tick)
	{
		if (state == RUNNING && empty && tick != last_tick)
			state = STOPPED; // may have been too late for this tick
		last_tick = tick;
	}

private:
	static constexpr uint64_t NDI_TIME_NS = 100; // unit of NDI timestamps
	static constexpr uint32_t SET_TICKS = 3;     // one more than frames, a tick may just be starting
	static constexpr uint32_t MAX_SET_ATTEMPTS = 10;

	static uint64_t round(uint64_t timestamp) { return timestamp - timestamp % NDI_TIME_NS; }

	// Arrival times are uneven, so frames keep the sender's spacing and slowly follow the receiver's clock.
	void schedule(uint64_t sender_time, uint64_t spacing, uint64_t now)
	{
		if (sender_time != last_sender_time)
			frame_timestamp += sender_time - last_sender_time;
		else if (now > frame_timestamp + spacing * 3 / 2) // frames are missing
			frame_timestamp += (now - frame_timestamp + spacing / 2) / spacing * spacing;
		else
			frame_timestamp += spacing;
		last_sender_time = sender_time;

		const int64_t error = (int64_t)(now - frame_timestamp);
		if (error >= -MAX_ERROR_NS && error <= MAX_ERROR_NS) {
			frame_timestamp += std::min<int64_t>(error, MAX_LATE_NS) / 64;
			late_since = 0;
			return;
		}
		if (!late_since)
			late_since = now;
		if (error < 0 || error > MAX_STALL_NS || now > late_since + CATCH_UP_NS) {
			frame_timestamp = now;
			late_since = 0;
		}
	}

	enum { STOPPED, RESET, SET, RUNNING } state = STOPPED;
	bool current = false;
	bool empty = false; // no frame was waiting before the last one handed on
	uint32_t ticks = 0;
	uint32_t set_attempts = 0;
	int64_t skipped = 0;
	int64_t behind = 0;          // OBS's clock against the time of the render ticks
	uint64_t last_timestamp = 0; // of the last frame handed on, in the time of the render ticks
	uint64_t last_call = 0;
	uint64_t last_tick = 0;
	uint64_t frame_timestamp = 0; // of the last new frame, without delay
	uint64_t last_sender_time = 0;
	uint64_t late_since = 0;
};
