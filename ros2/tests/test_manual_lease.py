"""Regression checks for races between the web writer and the ROS reader."""
from pathlib import Path
import unittest
from unittest.mock import patch

import web_mailbox as mailbox


class ManualLeaseTest(unittest.TestCase):
    def packet(self, stamp):
        return {'action':'manual','serial':3,'press':'a'*32,'direction':'forward','sent_ns':stamp}

    def test_age_is_sampled_after_the_file_read(self):
        now = 1_000_000_000

        def read(_):
            nonlocal now
            # A browser refresh landed while the WSL reader was opening the file.
            sent = now+500_000
            now += 700_000
            return self.packet(sent)

        with patch.object(mailbox,'read_json',read), patch.object(mailbox.time,'time_ns',lambda: now):
            lease, read_at, sample = mailbox.read_manual_lease(Path('.'),3,None)
        self.assertEqual(sample,'received')
        self.assertEqual(read_at-lease[0],200_000)

    def test_read_miss_does_not_cancel_or_extend_the_last_valid_lease(self):
        prior_stamp = 1_000_000_000
        previous = (prior_stamp, self.packet(prior_stamp))
        del previous[1]['sent_ns']
        for elapsed, live in ((80_000_000,True), (251_000_000,False)):
            with self.subTest(elapsed=elapsed):
                with patch.object(mailbox,'read_json',return_value=None), \
                        patch.object(mailbox.time,'time_ns',return_value=prior_stamp+elapsed):
                    lease, now, sample = mailbox.read_manual_lease(Path('.'),3,previous)
                self.assertIs(lease,previous)
                self.assertEqual(sample,'read_miss')
                self.assertIs(mailbox.fresh(lease[0],now,limit=mailbox.MANUAL_LEASE_NS),live)

    def test_out_of_order_or_future_packet_cannot_replace_the_lease(self):
        now = 1_000_000_000
        previous = (now-50_000_000, {'press':'a'*32})
        for stamp, why in ((now-60_000_000,'out_of_order'), (now+50_000_000,'stale_or_future')):
            with self.subTest(why=why):
                with patch.object(mailbox,'read_json',return_value=self.packet(stamp)), \
                        patch.object(mailbox.time,'time_ns',return_value=now):
                    lease, _, sample = mailbox.read_manual_lease(Path('.'),3,previous)
                self.assertIs(lease,previous)
                self.assertEqual(sample,why)


if __name__ == '__main__':
    unittest.main()
