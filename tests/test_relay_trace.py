import unittest
from gazebo.analyze_relay_trace import transactions,explain_omission


class RelayTraceTests(unittest.TestCase):
    def test_timeout_requires_age_flags_and_invalid_selection(self):
        rows=transactions(["RELAY_TRACE,I,1100000,1100000,0,10,11,1000000,1000000,4000,4000",
            "RELAY_TRACE,V,1100000,1100000,-1,0,4,0,0,0,1000000"])
        self.assertEqual(explain_omission(1000000,rows)["classification"],"native_timeout_rejection")
        for change in (dict(accel_selected=0),dict(accel_flags=0)):
            voter=rows[0]["voter"].copy()
            rows[0]["voter"].update(change)
            self.assertEqual(explain_omission(1000000,rows)["classification"],"consumed_but_unexplained")
            rows[0]["voter"]=voter

    def test_40ms_boundary_is_not_timeout_proof(self):
        rows=transactions(["RELAY_TRACE,I,1040000,1040000,0,10,11,1000000,1000000,4000,4000",
            "RELAY_TRACE,V,1040000,1040000,-1,0,4,0,0,0,1000000"])
        self.assertEqual(explain_omission(1000000,rows)["classification"],"consumed_but_unexplained")

    def test_copy_only_counts_when_generation_advances(self):
        for after,expected in ((10,"unexplained_or_outside_trace"),(11,"bookkeeping_consumption")):
            rows=transactions(["RELAY_TRACE,V,1000000,1000000,0,0,0,0,0,0,1000000",
                f"RELAY_TRACE,C,1000000,1000000,0,10,{after},1000000"])
            self.assertEqual(explain_omission(1000000,rows)["classification"],expected)

    def test_matching_publication_prevents_false_timeout_diagnosis(self):
        rows=transactions(["RELAY_TRACE,I,1100000,1100000,0,10,11,1000000,1000000,4000,4000",
            "RELAY_TRACE,V,1100000,1100000,-1,0,4,0,0,0,1000000",
            "RELAY_TRACE,S,1100000,1000000,4000,4000"])
        self.assertEqual(explain_omission(1000000,rows)["classification"],"consumed_but_unexplained")

    def test_same_clock_transactions_stay_separate(self):
        rows=transactions(["RELAY_TRACE,I,1100000,1100000,0,10,11,1000000,1000000,4000,4000",
            "RELAY_TRACE,V,1100000,1100000,-1,0,4,0,0,0,1000000",
            "RELAY_TRACE,I,1100000,1100000,0,11,12,1100000,1004000,4000,4000",
            "RELAY_TRACE,V,1100000,1100000,0,0,0,0,0,0,1004000",
            "RELAY_TRACE,S,1100000,1004000,4000,4000"])
        self.assertEqual(len(rows),2)
        self.assertEqual(rows[1]["inputs"][0]["sample_us"],1004000)


if __name__=="__main__":
    unittest.main()
