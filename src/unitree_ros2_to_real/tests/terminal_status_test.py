## @file terminal_status_test.py
# @brief Operator output preserves failure meaning and never implies physical motion.
"""Operator output preserves failure meaning and never implies physical motion."""
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.terminal_status import terminal_lines,reason_text,scene_status_line
from mission.short_journal import ShortJournal
from mission.planning_metrics import planning_stage

## @brief Check terminal status contracts, including live scene warning is not a mission result, second
#   attempt and home release are visible, periodic progress is not printed.
class Tests(unittest.TestCase):
    ## @brief Verify that live scene warning is not a mission result.
    def test_live_scene_warning_is_not_a_mission_result(self):
        text=scene_status_line('SCENE_SNAPSHOT_STALE:legs')
        self.assertIn('не итог расчёта',text)
        self.assertIn('SCENE_SNAPSHOT_STALE:legs',text)
        self.assertNotIn('не итог',scene_status_line('READY'))

    ## @brief Verify that second attempt and home release are visible.
    def test_second_attempt_and_home_release_are_visible(self):
        text=' '.join(terminal_lines(dict(event='mission_state',state='ARM_SCAN_POSE',
            reason='SECOND_ATTEMPT_AFTER_CONFIRMED_HOME',full_attempt=2,
            pending=dict(kind='compute',operation='retry_home_open'))))
        self.assertIn('Попытка: 2 / 2',text)
        self.assertIn('HOME подтверждён',text)
        self.assertIn('открытие гриппера в HOME',text)

    ## @brief Verify that periodic progress is not printed.
    def test_periodic_progress_is_not_printed(self):
        self.assertEqual(terminal_lines(dict(event='planning_progress',stage='collision_approach',elapsed_s=30.)),[])
        text=''.join(terminal_lines(dict(event='planning_stage',stage='collision_approach',status='completed',elapsed_s=51.)))
        self.assertIn('\n  Статус: завершено\n  Время: 51.0 с\n',text)

    ## @brief Verify that timeout and grasp planning explained.
    def test_timeout_and_grasp_planning_explained(self):
        text=' '.join(terminal_lines(dict(event='mission_state',state='BLOCKED',reason='PHASE_TIMEOUT',previous_phase_duration_s=180.)))
        self.assertIn('ОСТАНОВКА',text);self.assertIn('180.0 с',text);self.assertIn('PHASE_TIMEOUT',text)
        text=' '.join(terminal_lines(dict(event='mission_state',state='PLAN_GRASP',pending={})))
        self.assertIn('движение к объекту ещё не началось',text)
        self.assertIn('Head_upper ↔ link_3_m3',reason_text("{'reason':'COLLISION:Head_upper:link_3_m3','sample_index':772}"))

    ## @brief Verify that stage progress reaches terminal and small journal.
    # @throws ValueError when `COLLISION:Head_upper:link_3_m3`.
    def test_stage_progress_reaches_terminal_and_small_journal(self):
        with tempfile.TemporaryDirectory() as directory:
            terminal=io.StringIO();journal=ShortJournal(directory,'perception','test',terminal=terminal)
            request=dict(id=1,session_id='mission',operation='grasp_plan');metrics={}
            with self.assertRaisesRegex(ValueError,'COLLISION'):
                with planning_stage(metrics,'collision_home',request=request,progress=journal):
                    raise ValueError('COLLISION:Head_upper:link_3_m3')
            journal.close()
            rows=[json.loads(line) for line in journal.path.read_text().splitlines()]
            self.assertEqual([r['status'] for r in rows],['running','failed'])
            self.assertIn('возврат HOME',terminal.getvalue())
            self.assertIn('Обнаружена коллизия',terminal.getvalue())
            self.assertNotIn('sample_index',terminal.getvalue())
            self.assertFalse(journal.error)

    ## @brief Verify that terminal error does not stop file writer or calculation.
    def test_terminal_error_does_not_stop_file_writer_or_calculation(self):
        ## @brief Raise a terminal-write error while the regression verifies continued file recording and
        #   computation.
        class Broken:
            ## @brief Supply the synthetic write behavior used by this regression fixture; delegates to
            #   `BrokenPipeError`.
            # @param value Measured/configured value checked or projected by this helper.
            # @throws BrokenPipeError when `synthetic terminal closed`.
            def write(self,value):raise BrokenPipeError('synthetic terminal closed')
        with tempfile.TemporaryDirectory() as directory:
            journal=ShortJournal(directory,'test','session',terminal=Broken())
            for _ in range(2):journal.put('planning_stage',stage='graspnet',status='running')
            journal.close()
            self.assertEqual(journal.written,2);self.assertTrue(journal.terminal_error);self.assertFalse(journal.error)
        ## @brief Raise a progress-publication error without granting it control over planning completion.
        class FailedProgress:
            error=''
            ## @brief Supply the synthetic stage behavior used by this regression fixture; delegates to
            #   `OSError`.
            # @param args Additional positional values forwarded to the existing callable or retained by
            #   this fixture.
            # @throws OSError when `synthetic logging failure`.
            def stage(self,*args):raise OSError('synthetic logging failure')
        metrics={};progress=FailedProgress()
        with planning_stage(metrics,'graspnet',request=dict(id=1),progress=progress):pass
        self.assertEqual(metrics['planning_stages'][0]['status'],'completed')
        self.assertIn('synthetic',progress.error)

    ## @brief Verify that compute reports detection and counts without raw payload.
    def test_compute_reports_detection_and_counts_without_raw_payload(self):
        lines=terminal_lines(dict(event='compute_result',operation='detect',ok=True,found=True,summary=dict(elapsed_s=3.)))
        self.assertIn('объект найден',lines[0]);self.assertIn('3.0 с',lines[0])
        lines=terminal_lines(dict(event='compute_result',operation='grasp_plan',ok=False,reason='IK_FAIL',summary=dict(elapsed_s=2.,filter_counts=dict(decoded=31,after_depth=6,after_nms=6,ik_feasible=3))))
        self.assertIn('IK не нашёл',lines[0]);self.assertIn('вариантов после IK: 3',lines[1])

    ## @brief Verify that return accuracy is a warning without a stop message.
    def test_return_accuracy_is_a_warning_without_a_stop_message(self):
        for state,reason in [('RETURN_NAV_SETTLE','RETURN_ACCEPTABLE_CONFIRMATION'),
                             ('RETURNED_TO_START','RETURN_ARRIVED_ACCEPTABLE')]:
            text=''.join(terminal_lines(dict(event='mission_state',state=state,reason=reason)))
            self.assertIn('допустимым отклонением',text)
            self.assertIn(reason,text)
            self.assertNotIn('[ОСТАНОВКА]',text)
        text=''.join(terminal_lines(dict(event='mission_state',state='BLOCKED',reason='RETURN_LEFT_GOAL_TOLERANCE')))
        self.assertIn('[ОСТАНОВКА]',text)
        self.assertIn('допустимый радиус',text)

if __name__=='__main__':unittest.main()
