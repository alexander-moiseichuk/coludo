"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

Host tests of pull.py (CPython): the logger's text segments back to CLG3 files that decode.py reads, and the damaged
segments it must refuse.

    python3 -m unittest src/logger/test_pull.py
"""
import binascii
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import decode  # noqa: E402
import pull  # noqa: E402


def segment_text(boot: int, number: int, rows: list, events: tuple = (), crc: str = None) -> str:
    """A segment as the logger's console prints it (its `\\n` as the console turns them, `\\r\\n`)."""
    body = ''.join(';'.join(str(cell) for cell in row) + '\n' for row in rows)
    lines = ['segment %d %d 1250 %d' % (boot, number, 90_000 + number)]
    lines += body.splitlines()
    lines += ['event %s %d' % event for event in events]
    lines.append('end %d %s' % (len(rows), crc or '%08x' % binascii.crc32(body.encode())))
    return '\r\n'.join(lines) + '\r\n'


def rows(start_ms: int, count: int) -> list:
    """`count` rows from `start_ms`, 1.25 ms apart as at 800 Hz."""
    return [(start_ms + index * 5 // 4, index, -index, 2048, 3, -3, 0, 6_500_000 - index, 1_900_000)
            for index in range(count)]


class PullTest(unittest.TestCase):
    """The text export, parsed and written back."""

    def test_segments_become_clg3_files_decode_reads(self) -> None:
        first, second = rows(1000, 300), rows(1375, 50)
        text = '\r\n' + segment_text(4, 0, first) + 'I (12345) logger :: a log line between\r\n' + \
            segment_text(4, 1, second, (('launch', 1400),)) + 'export :: 2 segments, 350 records\r\n'
        segments, failed = pull.parse_segments(text)
        self.assertEqual(failed, [])
        self.assertEqual(sorted(segments), [0, 1])
        self.assertEqual(segments[1]['events'], [('launch', 1400)])
        files = pull.clg3_files(4, [segments[0], segments[1]])
        self.assertEqual([name for name, _ in files], ['b00004_s0000.bin'])
        header, records = decode.records(files[0][1])
        # the MCU clock at the last record: segment 1 opened at 90_001 on its first record's 1375 ms, the last is 61 ms later
        self.assertEqual((header['boot'], header['segment'], header['period'], header['mcu']), (4, 0, 1, 90_062))
        self.assertEqual(records, first + second)

    def test_a_long_boot_is_cut_between_segments(self) -> None:
        segments = [{'number': number, 'period_us': 1250, 'mcu_ms': number, 'records': rows(number * 10_000, 5000),
                     'events': []} for number in range(5)]
        files = pull.clg3_files(9, segments)
        self.assertEqual([name for name, _ in files], ['b00009_s0000.bin', 'b00009_s0001.bin', 'b00009_s0002.bin'])
        counts = [len(decode.records(data)[1]) for _, data in files]
        self.assertEqual(counts, [10_000, 10_000, 5000])

    def test_damaged_segments_are_refused(self) -> None:
        good = segment_text(1, 0, rows(0, 10))
        # a byte dropped in a row, a CRC that does not match, a count short, a segment cut before its end
        dropped = good.replace('2048;3', '2048;', 1)
        wrong = segment_text(1, 1, rows(0, 10), crc='00000000')
        short = good.replace('end 10 ', 'end 9 ').replace('segment 1 0 ', 'segment 1 2 ')
        cut = segment_text(1, 3, rows(0, 10)).rsplit('end', 1)[0]
        segments, failed = pull.parse_segments(dropped + wrong + short + cut)
        self.assertEqual(segments, {})
        self.assertEqual(sorted(failed), [0, 1, 2, 3])
        # and a garbled header line is no segment at all, its rows ignored
        segments, failed = pull.parse_segments('segment 1 x 1250 0\r\n1;2;3;4;5;6;7;8;9\r\nend 1 00000000\r\n')
        self.assertEqual((segments, failed), ({}, []))


if __name__ == '__main__':
    unittest.main()
