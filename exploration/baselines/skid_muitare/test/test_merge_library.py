#!/usr/bin/env python3
"""The merge stage's library tests (test/merge, written for pytest) as one unittest, so that the package's test run
counts them: every one must pass and none may be skipped."""
import os
import unittest

import pytest

HERE = os.path.dirname(os.path.realpath(__file__))


class Count:
    def __init__(self):
        self.passed, self.other = 0, []

    def pytest_runtest_logreport(self, report):
        if report.when == 'call' and report.passed:
            self.passed += 1
        elif report.failed or report.skipped:
            self.other.append('%s %s (%s)' % (report.outcome, report.nodeid, report.when))


class MergeLibrary(unittest.TestCase):
    def test_all_pass_and_none_is_skipped(self):
        count = Count()
        code = pytest.main(['-q', '-p', 'no:cacheprovider', os.path.join(HERE, 'merge')], plugins=[count])
        self.assertEqual(count.other, [])
        self.assertEqual(int(code), 0)
        self.assertGreaterEqual(count.passed, 96)
        print('merge library: %d tests passed' % count.passed)


if __name__ == '__main__':
    unittest.main()
