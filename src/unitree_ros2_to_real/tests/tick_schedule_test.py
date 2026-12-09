"""Due health checks precede further callbacks without manufacturing receipts."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.tick_schedule import spin_with_tick


class TickScheduleTests(unittest.TestCase):
    def run_loop(self, work=.03, callback=.08, count=4):
        clock=[0.0];events=[];ticks=[];source_stamp=[0.0]
        def tick():
            ticks.append(clock[0]);events.append('tick')
            clock[0]+=work
        def spin_once(*,timeout_sec):
            self.assertGreater(timeout_sec,0)
            events.append('callback');clock[0]+=callback
        node=SimpleNamespace(prioritized_tick_period_s=.02,tick=tick)
        spin_with_tick(node,SimpleNamespace(spin_once=spin_once),
            lambda:len(ticks)<count,lambda:clock[0])
        return ticks,events,source_stamp[0]

    def test_due_tick_precedes_another_busy_callback(self):
        ticks,events,_=self.run_loop()
        self.assertEqual(events,['tick','callback','tick','callback','tick','callback','tick'])
        self.assertTrue(all(b-a<.12 for a,b in zip(ticks,ticks[1:])))

    def test_overrun_skips_missed_slots_without_a_catchup_burst(self):
        ticks,events,_=self.run_loop(work=.335,callback=.008)
        self.assertGreaterEqual(events.count('callback'),3)
        self.assertNotIn(('tick','tick'),list(zip(events,events[1:])))
        self.assertTrue(all(b-a>.335 for a,b in zip(ticks,ticks[1:])))

    def test_scheduler_never_renews_a_source_receipt(self):
        ticks,_,source_stamp=self.run_loop(work=.335,callback=.008)
        self.assertEqual(source_stamp,0.0)
        self.assertGreater(ticks[-1]-source_stamp,.5)

    def test_tick_failure_is_not_swallowed(self):
        def tick():raise RuntimeError('invalid scene')
        node=SimpleNamespace(prioritized_tick_period_s=.02,tick=tick)
        with self.assertRaisesRegex(RuntimeError,'invalid scene'):
            spin_with_tick(node,None,lambda:True,lambda:0.0)

    def test_invalid_periods_fail_before_execution(self):
        for value in (0,-1,True,float('nan'),float('inf')):
            with self.subTest(value=value),self.assertRaises(ValueError):
                spin_with_tick(SimpleNamespace(prioritized_tick_period_s=value),None,lambda:False)

    def test_graph_checks_remain_current_during_repeated_long_ticks(self):
        clock=[0.0];ticks=[];graphs=[]
        def tick():ticks.append(clock[0]);clock[0]+=.335
        def spin_once(*,timeout_sec):clock[0]+=.008
        node=SimpleNamespace(prioritized_tick_period_s=.02,tick=tick,
            prioritized_graph_refresh=(.1,lambda:graphs.append(clock[0])))
        spin_with_tick(node,SimpleNamespace(spin_once=spin_once),lambda:len(ticks)<5,lambda:clock[0])
        self.assertGreaterEqual(len(graphs),5)
        self.assertLess(max(b-a for a,b in zip(graphs,graphs[1:])),.5)


if __name__=='__main__':unittest.main()
