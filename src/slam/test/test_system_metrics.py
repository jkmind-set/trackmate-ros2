"""Unit tests for TrackMate system resource metric parsing helpers."""
import os
import tempfile
import unittest
from collections import namedtuple

from slam.system_metrics import (
    parse_cpu_temp_c,
    parse_meminfo_mb,
    parse_uptime_sec,
    read_system_metrics,
)

_DiskUsage = namedtuple('_DiskUsage', ['total', 'used', 'free'])


class SystemMetricsTests(unittest.TestCase):
    def test_parse_cpu_temp_c(self):
        self.assertEqual(parse_cpu_temp_c('46300\n'), 46.3)
        self.assertEqual(parse_cpu_temp_c('51.25'), 51.2)
        self.assertIsNone(parse_cpu_temp_c(''))
        self.assertIsNone(parse_cpu_temp_c('not-a-number'))
        self.assertIsNone(parse_cpu_temp_c('nan'))

    def test_parse_meminfo_mb(self):
        sample = (
            'MemTotal:       16608176 kB\n'
            'MemFree:        12000000 kB\n'
            'MemAvailable:   14762304 kB\n'
            'Buffers:          100000 kB\n'
        )
        used_mb, total_mb = parse_meminfo_mb(sample)
        self.assertEqual(total_mb, 16219)
        self.assertEqual(used_mb, 1803)

        # Fallback when MemAvailable is absent
        legacy = (
            'MemTotal:       4194304 kB\n'
            'MemFree:        1048576 kB\n'
            'Buffers:         524288 kB\n'
            'Cached:          524288 kB\n'
        )
        self.assertEqual(parse_meminfo_mb(legacy), (2048, 4096))
        self.assertEqual(parse_meminfo_mb(''), (None, None))
        self.assertEqual(parse_meminfo_mb('MalformedLine\n'), (None, None))

    def test_parse_uptime_sec(self):
        self.assertEqual(parse_uptime_sec('9166.45 29780.53\n'), 9166)
        self.assertEqual(parse_uptime_sec('0.9 0.1'), 0)
        self.assertIsNone(parse_uptime_sec(''))
        self.assertIsNone(parse_uptime_sec('-12.5 0.0'))
        self.assertIsNone(parse_uptime_sec('bad'))

    def test_read_system_metrics_valid_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            t_path = os.path.join(tmp, 'temp')
            m_path = os.path.join(tmp, 'meminfo')
            u_path = os.path.join(tmp, 'uptime')
            with open(t_path, 'w', encoding='utf-8') as f:
                f.write('51250\n')
            with open(m_path, 'w', encoding='utf-8') as f:
                f.write('MemTotal: 8388608 kB\nMemAvailable: 6291456 kB\n')
            with open(u_path, 'w', encoding='utf-8') as f:
                f.write('3605.7 12000.1\n')

            metrics = read_system_metrics(
                thermal_path=t_path,
                meminfo_path=m_path,
                uptime_path=u_path,
                disk_path='/',
                loadavg_fn=lambda: (1.234, 0.9, 0.8),
                disk_usage_fn=lambda _p: _DiskUsage(total=1000, used=125, free=875),
            )
            self.assertEqual(
                metrics,
                {
                    'cpu_temp_c': 51.2,
                    'cpu_load_1m': 1.23,
                    'mem_used_mb': 2048,
                    'mem_total_mb': 8192,
                    'disk_used_pct': 12.5,
                    'uptime_sec': 3605,
                },
            )

    def test_read_system_metrics_missing_files_graceful_null(self):
        def _boom(*_args, **_kwargs):
            raise OSError('simulated failure')

        metrics = read_system_metrics(
            thermal_path='/nonexistent/thermal_zone0/temp',
            meminfo_path='/nonexistent/meminfo',
            uptime_path='/nonexistent/uptime',
            disk_path='/nonexistent',
            loadavg_fn=_boom,
            disk_usage_fn=_boom,
        )
        self.assertEqual(
            metrics,
            {
                'cpu_temp_c': None,
                'cpu_load_1m': None,
                'mem_used_mb': None,
                'mem_total_mb': None,
                'disk_used_pct': None,
                'uptime_sec': None,
            },
        )


if __name__ == '__main__':
    unittest.main()
