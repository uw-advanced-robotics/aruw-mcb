/*
 * Copyright (c) 2026 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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
#ifndef ARUWSRC_RTT_BUFFER_WRITER_HPP_
#define ARUWSRC_RTT_BUFFER_WRITER_HPP_

#include <cmath>
#include <cstring>
#include <type_traits>

namespace aruwsrc::communication::rtt
{
/**
 * Zero-allocation JSON writer. Overflow invalidates the writer, and the caller must check `good()`
 * before using the buffer.
 */
class RttBufferWriter
{
public:
    RttBufferWriter(char* data, std::size_t capacity) : data(data), capacity(capacity) {}

    /**
     * Append a single character to the buffer.
     * If the buffer is full, the writer becomes invalid.
     */
    void append(char c)
    {
        if (length < capacity)
            data[length++] = c;
        else
            valid = false;
    }

    void appendNullPtr()
    {
        if (length < capacity)
            data[length] = '\0';
        else
            valid = false;
    }

    /**
     * Append a null-terminated string to the buffer.
     * If the buffer does not have enough space, the writer becomes invalid.
     */
    void append(const char* text)
    {
        if (!text) return;
        auto size = std::strlen(text);
        if (size > capacity - length)
        {
            valid = false;
            return;
        }
        std::memcpy(data + length, text, size);
        length += size;
    }

    /**
     * Append a string in quotes to the buffer.
     * If the buffer does not have enough space, the writer becomes invalid.
     */
    void quoted(const char* text)
    {
        append('"');
        if (text)
        {
            while (*text && valid)
            {
                const auto c = static_cast<unsigned char>(*text++);
                if (c == '"' || c == '\\') append('\\');
                if (c < 0x20)
                {
                    constexpr char hex[] = "0123456789abcdef";
                    append("\\u00");
                    append(hex[c >> 4]);
                    append(hex[c & 15]);
                }
                else
                    append(static_cast<char>(c));
            }
        }
        append('"');
    }

    /**
     * Append a string of a given size to the buffer.
     * If the buffer does not have enough space, the writer becomes invalid.
     */
    void appendSpan(const char* text, std::size_t size)
    {
        if (size > capacity - length)
        {
            valid = false;
            return;
        }
        std::memcpy(data + length, text, size);
        length += size;
    }

    /**
     * Append an unsigned integer to the buffer.
     * If the buffer does not have enough space, the writer becomes invalid.
     */
    template <typename Unsigned>
    void unsignedInteger(Unsigned value)
    {
        char digits[20];
        std::size_t count = 0;
        do
        {
            digits[count++] = '0' + value % 10;
            value /= 10;
        } while (value);
        while (count) append(digits[--count]);
    }

    /**
     * Append a value of any supported type to the buffer.
     * If the buffer does not have enough space, the writer becomes invalid.
     */
    template <typename T>
    void value(const T& v)
    {
        if constexpr (std::is_same_v<T, bool>)
            append(v ? "true" : "false");
        else if constexpr (std::is_integral_v<T>)
        {
            using Unsigned = std::make_unsigned_t<T>;
            Unsigned magnitude = static_cast<Unsigned>(v);
            if constexpr (std::is_signed_v<T>)
            {
                if (v < 0)
                {
                    append('-');
                    magnitude = Unsigned{0} - magnitude;
                }
            }
            unsignedInteger(magnitude);
        }
        else if constexpr (std::is_floating_point_v<T>)
        {
            // Preserve the existing three-decimal, truncating fixed-point representation.
            // Stay in the input type: Cortex-M4 has single-precision hardware, not double.
            const T scaled = v * static_cast<T>(1000);
            if (!std::isfinite(scaled) || scaled >= static_cast<T>(2147483648.0) ||
                scaled < static_cast<T>(-2147483648.0))
            {
                append("null");
                return;
            }
            const int32_t fixed = static_cast<int32_t>(scaled);
            const uint32_t magnitude = fixed < 0 ? uint32_t{0} - uint32_t(fixed) : fixed;
            if (fixed < 0) append('-');
            unsignedInteger(magnitude / 1000);
            append('.');
            append(static_cast<char>('0' + (magnitude / 100) % 10));
            append(static_cast<char>('0' + (magnitude / 10) % 10));
            append(static_cast<char>('0' + magnitude % 10));
        }
        else if constexpr (std::is_convertible_v<T, const char*>)
            quoted(v);
        else
            static_assert(std::is_arithmetic_v<T>, "Unsupported type for JSON logging");
    }

    /**
     * Get the current size of the buffer.
     */
    std::size_t size() const { return length; }

    /**
     * Check if the buffer is valid.
     */
    bool good() const { return valid; }

private:
    char* data;
    std::size_t capacity;
    std::size_t length = 0;
    bool valid = true;
};
}  // namespace aruwsrc::communication::rtt

#endif
