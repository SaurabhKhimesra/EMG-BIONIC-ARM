"""Parsing for the telemetry the STM32 sends up the wire.

The firmware prints one line per ADC conversion on USART3, 115200 8N1:

    adc_res=<count>\r\n

That single line is the whole protocol. Everything else in main.c that used
to print (raw/filtered pairs, the envelope value) is commented out in the
build that ships here, so there is nothing else to parse.

Nothing in this module imports rclpy or pyserial, so it can be unit tested
without ROS and without the board attached.
"""

import re

# 12 bit ADC on the F446, so counts are 0..4095.
ADC_MAX = 4095

_SAMPLE = re.compile(rb"adc_res=(\d{1,5})")


def parse_line(line):
    """Return the ADC count in a single line, or None if there isn't one.

    Accepts bytes or str. Anything that isn't a well formed sample (boot
    chatter, a half line, an out of range count) comes back as None rather
    than raising, because all three show up on a real UART.
    """
    if isinstance(line, str):
        line = line.encode("utf-8", "replace")
    match = _SAMPLE.search(line)
    if match is None:
        return None
    value = int(match.group(1))
    return value if 0 <= value <= ADC_MAX else None


class SampleStream:
    """Reassembles samples from arbitrary chunks of serial data.

    A read from the port gives you whatever happened to be in the buffer, so
    lines arrive split down the middle. Feed whatever you get and take the
    complete samples back out.
    """

    def __init__(self, max_buffer=4096):
        self._buf = bytearray()
        self._max_buffer = max_buffer

    def feed(self, chunk):
        """Feed raw bytes (or str) and yield each complete sample as an int."""
        if isinstance(chunk, str):
            chunk = chunk.encode("utf-8", "replace")
        self._buf.extend(chunk)

        # If we never see a terminator the buffer would grow forever. Drop the
        # front and keep going rather than dying on a noisy line.
        if len(self._buf) > self._max_buffer:
            del self._buf[: -self._max_buffer // 2]

        samples = []
        while True:
            index = self._buf.find(b"\n")
            if index < 0:
                break
            line = bytes(self._buf[:index])
            del self._buf[: index + 1]
            value = parse_line(line)
            if value is not None:
                samples.append(value)
        return samples

    @property
    def pending(self):
        """Bytes held back waiting for a line ending. Useful in tests."""
        return bytes(self._buf)
