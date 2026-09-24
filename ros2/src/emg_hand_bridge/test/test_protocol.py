import pytest

from emg_hand_bridge.protocol import ADC_MAX, SampleStream, parse_line


@pytest.mark.parametrize(
    "line,expected",
    [
        (b"adc_res=1934\r\n", 1934),
        (b"adc_res=0", 0),
        (b"adc_res=4095", ADC_MAX),
        ("adc_res=512", 512),
    ],
)
def test_parses_a_sample(line, expected):
    assert parse_line(line) == expected


@pytest.mark.parametrize(
    "line",
    [
        b"",
        b"\r\n",
        b"adc_res=",
        b"Filtered: 80",
        b"adc_res=4096",  # above the 12 bit range, so not a real reading
        b"adc_res=99999",
    ],
)
def test_rejects_anything_else(line):
    assert parse_line(line) is None


def test_survives_undecodable_bytes():
    # A UART that is opened mid-frame hands you bytes that are not UTF-8.
    assert parse_line(b"\xff\xfeadc_res=300") == 300


def test_reassembles_a_line_split_across_reads():
    stream = SampleStream()
    assert stream.feed(b"adc_res=19") == []
    assert stream.feed(b"34\r\n") == [1934]


def test_several_samples_in_one_read():
    stream = SampleStream()
    chunk = b"adc_res=100\r\nadc_res=200\r\nadc_res=300\r\n"
    assert stream.feed(chunk) == [100, 200, 300]


def test_holds_back_a_partial_trailing_line():
    stream = SampleStream()
    assert stream.feed(b"adc_res=100\r\nadc_res=2") == [100]
    assert stream.pending == b"adc_res=2"
    assert stream.feed(b"00\r\n") == [200]


def test_skips_boot_chatter():
    stream = SampleStream()
    got = stream.feed(b"garbage from reset\r\nadc_res=42\r\n")
    assert got == [42]


def test_buffer_does_not_grow_without_a_line_ending():
    stream = SampleStream(max_buffer=100)
    stream.feed(b"x" * 500)
    assert len(stream.pending) <= 100
    # Still usable once a real line turns up.
    assert stream.feed(b"adc_res=777\r\n") == [777]
