/*
 * Copyright (c) 2025-2026 Advanced Robotics at the University of Washington <robomstr@uw.edu>
 *
 * This file is part of aruw-mcb.
 *
 * aruw-mcb is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * aruw-mcb is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with aruw-mcb.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef RTT_TELEMETRY_HPP_
#define RTT_TELEMETRY_HPP_

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <type_traits>

#include "tap/util_macros.hpp"

#include "aruwsrc/communication/rtt/rtt_buffer_writer.hpp"
#include "aruwsrc/communication/rtt/rtt_connection_state.hpp"
#include "aruwsrc/communication/rtt/rtt_led_animator.hpp"
#include "modm/container/deque.hpp"
#include "modm/processing/protothread.hpp"

// Forward declarations
namespace tap
{
class Drivers;
}  // namespace tap

namespace aruwsrc::communication::rtt
{
struct RttErrorHelper;  // Forward declaration for friend access

static constexpr size_t MAX_QUEUED_MESSAGES = 100;
static constexpr size_t MAX_MESSAGE_SIZE = 100;

class QueuedMessage
{
public:
    char data[MAX_MESSAGE_SIZE];
    size_t length;

    QueuedMessage() : data{0}, length(0) {}
};

// Single-context queue: all write operations must run on the main loop
class MessageQueue
{
public:
    /**
     * Check if the queue is empty.
     * @return true if the queue is empty, false otherwise
     */
    bool isEmpty() const { return count == 0; }

    /**
     * Check if the queue is full.
     * @return true if the queue is full, false otherwise
     */
    bool isFull() const { return count == MAX_QUEUED_MESSAGES; }

    /**
     * Get the current size of the queue.
     * @return the number of messages in the queue
     */
    std::size_t getSize() const { return count; }

    /**
     * Get the message at the specified index.
     * @param index The index of the message to retrieve (0-based)
     */
    QueuedMessage& get(std::size_t index) { return slots[(front + index) % MAX_QUEUED_MESSAGES]; }

    /**
     * Get the message at the back of the queue.
     * @return A reference to the message at the back of the queue
     */
    QueuedMessage& getBack() { return slots[(front + count - 1) % MAX_QUEUED_MESSAGES]; }

    /**
     * Get the message at the front of the queue.
     * @return A reference to the message at the front of the queue
     */
    QueuedMessage& getFront() { return slots[front]; }

    /**
     * Append a new message to the back of the queue. If the queue is full, the oldest message will
     * be dropped to make room.
     * @return A reference to the newly appended message
     */
    QueuedMessage& append()
    {
        if (isFull())
        {
            removeFront();  // Drop the oldest message to make room
        }
        QueuedMessage& msg = slots[(front + count) % MAX_QUEUED_MESSAGES];
        ++count;
        return msg;
    }

    void removeFront()
    {
        front = (front + 1) % MAX_QUEUED_MESSAGES;
        --count;
    }
    void removeBack() { --count; }

private:
    QueuedMessage slots[MAX_QUEUED_MESSAGES];
    std::size_t front = 0;
    std::size_t count = 0;
};

/**
 * RTT (Real Time Transfer) telemetry handler for sending debug and diagnostic
 * information to the host through J-Link RTT protocol without halting the target.
 *
 * Provides heartbeat functionality and comprehensive logging
 * of robot subsystem data.
 */
class RttTelemetry : public modm::pt::Protothread
{
public:
    /**
     * Constructor
     * @param drivers Pointer to the global drivers instance
     */
    RttTelemetry(tap::Drivers* drivers);

    /**
     * Asynchronous telemetry update using modm protothreads.
     *
     * @return false when protothread completes (which never happens as this runs in infinite loop)
     */
    mockable bool updateTelemetryAsync();

    template <typename T>
    void logSignal(const char* label, const T& value)
    {
        emit_scalar_json_and_queue(label, value);
    }

    template <typename T, size_t N>
    void logSignal(const char* label, const T (&values)[N])
    {
        if constexpr (N == 1)
            emit_scalar_json_and_queue(label, values[0]);
        else
            emit_array_json_and_queue(label, values);
    }

    template <typename T, typename... Ts>
    void logSignal(const char* label, T v0, Ts... rest)
    {
        constexpr size_t N = sizeof...(rest) + 1;
        T vals[N] = {v0, rest...};
        logSignal(label, vals);
    }

    template <typename... Args>
    void println(const char* first, Args... rest)
    {
        auto msg = printQueue.append();
        RttBufferWriter writer(msg.data, MAX_MESSAGE_SIZE);

        writer.append(first); //TODO: check if we need to append separators of any kind after each argument
        (writer.append(rest), ...);

        queueMessage(msg.data, printQueue, &logMessageDeadlineMillis);
    }

    ConnectionState getConnectionState() const { return connectionState; }

    int getMessageQueueSize() const { return messageQueue.getSize(); }

    int getPrintQueueSize() const { return printQueue.getSize(); }

    int getErrorQueueSize() const { return errorQueue.getSize(); }

    bool getProcessingLogMessage() const { return logMessageProcessing; }

    bool getProcessingErrorMessage() const { return errorMessageProcessing; }

    /**
     * Segger's printf-style telemetry hook. Intentionally unused; println() is queued and framed.
     * See segger_rtt_wrapper.cpp for more details.
     */
    // int printf(const char* format, ...);

    /**
     * Blocking function that's already called by protothread, so no need to call manually. Only
     * public for use by `modm_abort()`.
     */
    mockable void sendQueuedMessages();

#if !defined(ENV_UNIT_TESTS) || !defined(PLATFORM_HOSTED)
private:
#endif
    // Friend declaration to allow RAISE_ERROR macro access to protected logError
    friend struct aruwsrc::communication::rtt::RttErrorHelper;

protected:
    /**
     * Queue a structured error message for telemetry.
     *
     * This method is protected and should only be called via the RAISE_ERROR macro.
     */
    template <typename... Args>
    void logError(const char* first, Args... rest)
    {
        std::string msg;
        msg.reserve(MAX_MESSAGE_SIZE);

        auto append = [&](const char* s)
        {
            if (s) msg += s;
        };

        (append(first), ..., append(rest));

        queueMessage(msg.c_str(), errorQueue, &errorMessageDeadlineMillis);
    }

#if !defined(ENV_UNIT_TESTS) || !defined(PLATFORM_HOSTED)
private:
#endif
    tap::Drivers* drivers;

    // Deadline (ms) until which the message indicator keeps the row animation active
    uint32_t messageIndicatorDeadlineMillis;
    static constexpr uint32_t MESSAGE_INDICATOR_MS = 1000;

    static constexpr std::size_t rttLineOverhead = 3;  // "{", "}\n"

    RttLedAnimator ledAnimator;

    // Total messages sent
    uint32_t messageCounter;

    // Flag to track if we've received first RTT input
    bool firstInputReceived;

    // Message queue for asynchronous transmission
    bool ozoneMode;

    ConnectionState connectionState;

    static constexpr uint32_t MESSAGE_DURATION = 600;

    uint32_t errorMessageDeadlineMillis = 0;
    uint32_t logMessageDeadlineMillis = 0;

    bool logMessageProcessing = false;
    bool errorMessageProcessing = false;

    MessageQueue messageQueue;

    // Separate queue for println() messages to avoid interference with JSON telemetry
    MessageQueue printQueue;

    // Separate queue for error messages to prioritize delivery
    MessageQueue errorQueue;

    /**
     * Queue a message for asynchronous transmission
     */
    void queueMessage(const char* message, MessageQueue& queue, uint32_t* deadlineMillis = nullptr);

    /**
     * Queue timestamp, robot type, and counter
     */
    void logHeartbeatInfo();

    template <class T>
    void append_json_value(std::string& out, const T& v)
    {
        if constexpr (std::is_floating_point_v<T>)
        {
            char buf[64];
            int vq = static_cast<int32_t>(v * 1000);
            if (vq < 0)
            {
                std::snprintf(
                    buf,
                    sizeof(buf),
                    "-%d.%03d",
                    std::abs(vq) / 1000,
                    std::abs(vq) % 1000);
            }
            else
            {
                std::snprintf(buf, sizeof(buf), "%d.%03d", vq / 1000, vq % 1000);
            }
            out += buf;
        }
        else if constexpr (std::is_integral_v<T> && !std::is_same_v<T, bool>)
        {
            out += std::to_string(static_cast<long long>(v));
        }
        else if constexpr (std::is_same_v<T, bool>)
        {
            out += (v ? "true" : "false");
        }
        else if constexpr (std::is_convertible_v<T, const char*>)
        {
            out += '"';
            for (const char* p = static_cast<const char*>(v); *p; ++p)
            {
                if (*p == '"' || *p == '\\') out += '\\';
                out += *p;
            }
            out += '"';
        }
        else
        {
            static_assert(std::is_arithmetic_v<T>, "Unsupported type for JSON logging");
        }
    }

    template <typename T>
    void emit_scalar_json_and_queue(const char* label, const T& v)
    {
        std::string msg;
        msg.reserve(64);
        msg += "\"";
        msg += label;
        msg += "\":";
        append_json_value(msg, v);
        queueMessage(msg.c_str(), messageQueue);
    }

    template <typename T, size_t N>
    void emit_array_json_and_queue(const char* label, const T (&arr)[N])
    {
        std::string msg;
        msg.reserve(32 + N * 16);
        msg += "\"";
        msg += label;
        msg += "\":[";

        for (size_t i = 0; i < N; ++i)
        {
            if (i) msg += ',';
            append_json_value(msg, arr[i]);
        }
        msg += "]";
        queueMessage(msg.c_str(), messageQueue);
    }

    /**
     * Ensures there is enough RTT space for the next message.
     * If not, clears the queue and raises an error.
     *
     * @return true if there is enough space, false if queue was cleared
     */
    bool ensureSpaceOrClearQueue(
        MessageQueue& queue,
        std::size_t requiredSpace,
        std::size_t available,
        std::size_t currentSize);

    void appendEvents(
        char* out_buf,
        std::size_t& out_len,
        MessageQueue& queue,
        const char* label,
        std::size_t available);
};

}  // namespace aruwsrc::communication::rtt

#endif  // RTT_TELEMETRY_HPP_
