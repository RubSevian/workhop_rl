## @file tick_timing_test.py
# @brief Diagnostic clocks distinguish work inside a tick from gaps between ticks.
"""Diagnostic clocks distinguish work inside a tick from gaps between ticks."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from mission.tick_timing import TickTiming
from mission.compute_scheduling import thread_counters,thread_elapsed


## @brief Check tick timing contracts, including slow publish and external gap preserve previous tick, fast
#   tick does not enqueue or require journal, scheduler wait disabled is unknown and switches have real
#   deltas.
class TimingTest(unittest.TestCase):
    ## @brief Verify that slow publish and external gap preserve previous tick.
    def test_slow_publish_and_external_gap_preserve_previous_tick(self):
        journal = Mock()
        node = SimpleNamespace(short_journal=journal, input_diagnostics=Mock(),
            scene_stage_timing={'body_pairs':{'wall_s':.03,'thread_cpu_s':.005}})
        with patch('mission.tick_timing.time.monotonic_ns', side_effect=[0, 10_000_000, 130_000_000]), patch('mission.tick_timing.time.thread_time_ns', side_effect=[0, 5_000_000, 6_000_000]):
            first = TickTiming()
            first.mark('status_encode')
            first.finish(node)
        row = journal.put.call_args.kwargs['tick']
        self.assertEqual(row['scene_stages'],node.scene_stage_timing)
        self.assertAlmostEqual(row['stages']['status_publish']['wall_s'], .12)
        self.assertAlmostEqual(row['stages']['status_publish']['thread_cpu_s'], .001)
        with patch('mission.tick_timing.time.monotonic_ns', side_effect=[400_000_000, 405_000_000]), patch('mission.tick_timing.time.thread_time_ns', side_effect=[16_000_000, 17_000_000]):
            TickTiming().finish(node)
        data = journal.put.call_args.kwargs
        self.assertEqual(data['previous_tick'], row)
        self.assertAlmostEqual(data['tick']['between_ticks_wall_s'], .27)
        self.assertAlmostEqual(data['tick']['between_ticks_thread_cpu_s'], .01)

    ## @brief Verify that fast tick does not enqueue or require journal.
    def test_fast_tick_does_not_enqueue_or_require_journal(self):
        node = SimpleNamespace(short_journal=Mock())
        with patch('mission.tick_timing.time.monotonic_ns', side_effect=[0, 1_000_000]), patch('mission.tick_timing.time.thread_time_ns', side_effect=[0, 1_000_000]):
            TickTiming().finish(node)
        node.short_journal.put.assert_not_called()
        node.short_journal = None
        TickTiming().finish(node)

    ## @brief Verify that scheduler wait disabled is unknown and switches have real deltas.
    def test_scheduler_wait_disabled_is_unknown_and_switches_have_real_deltas(self):
        for enabled in (False,True):
            reads=iter(['1','100 200000000 8','1','100 500000000 9'] if enabled else ['0','0'])
            usage=[SimpleNamespace(ru_nvcsw=10,ru_nivcsw=2),
                   SimpleNamespace(ru_nvcsw=11,ru_nivcsw=6)]
            with patch('mission.compute_scheduling.Path.read_text',side_effect=lambda:next(reads)), \
                 patch('mission.compute_scheduling.resource.getrusage',side_effect=usage), \
                 patch('mission.compute_scheduling.time.monotonic_ns',side_effect=[0,500_000_000]), \
                 patch('mission.compute_scheduling.time.thread_time_ns',side_effect=[0,100_000_000]):
                result=thread_elapsed(thread_counters(context_switches=True))
            self.assertEqual(result['voluntary_switches'],1)
            self.assertEqual(result['involuntary_switches'],4)
            self.assertEqual(result['off_cpu_s'],.4)
            self.assertEqual(result['schedstats_available'],enabled)
            self.assertEqual(result['runqueue_wait_s'],.3 if enabled else None)

    ## @brief Verify that extra scheduler result is emitted only for slow ticks.
    def test_extra_scheduler_result_is_emitted_only_for_slow_ticks(self):
        node=SimpleNamespace(short_journal=Mock(),input_diagnostics=Mock())
        with patch('mission.tick_timing.thread_counters',return_value={'cpu_ns':0}) as start, \
             patch('mission.tick_timing.thread_elapsed',return_value={'runqueue_wait_s':None}) as finish, \
             patch('mission.tick_timing.time.monotonic_ns',side_effect=[0,1_000_000]), \
             patch('mission.tick_timing.time.thread_time_ns',side_effect=[0,1_000_000]):
            TickTiming(scheduling=True).finish(node)
        start.assert_called_once();finish.assert_not_called();node.short_journal.put.assert_not_called()
        with patch('mission.tick_timing.thread_counters',return_value={'cpu_ns':0}), \
             patch('mission.tick_timing.thread_elapsed',return_value={'runqueue_wait_s':None}), \
             patch('mission.tick_timing.time.monotonic_ns',side_effect=[200_000_000,350_000_000]), \
             patch('mission.tick_timing.time.thread_time_ns',side_effect=[0,10_000_000]):
            TickTiming(scheduling=True).finish(node)
        self.assertEqual(node.short_journal.put.call_args.kwargs['tick']['scheduling'],{'runqueue_wait_s':None})


if __name__ == '__main__':
    unittest.main()
