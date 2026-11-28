import unittest
from scene_state import SceneState, reduce_log


def apply(messages, state=None):
    state = state or SceneState()
    for message in messages:
        state = reduce_log(state, message)
    return state


class StateTests(unittest.TestCase):
    def test_unified_inspection_then_transport(self):
        state = apply(['[I1] INSPECTION START visits=3 -> HOME', 'Waiting for battery...'])
        self.assertEqual(state.tree, 'RUNNING')
        state = apply(['Battery: 80.0% -> OK', 'Station: checking...', 'Station: ready -> SUCCESS',
                       'Move: result -> SUCCESS'], state)
        self.assertEqual((state.move, state.tree), ('SUCCESS', 'RUNNING'))
        state = reduce_log(state, 'FINISHED I1 SUCCEEDED RETURN_HOME report="/tmp/report" photo_count=3')
        self.assertEqual(state.tree, 'SUCCESS')
        state = reduce_log(state, '[T1] START C -> A')
        self.assertEqual((state.battery, state.station, state.move, state.tree),
                         ('IDLE', 'IDLE', 'IDLE', 'RUNNING'))
        state = apply(['Move: goal accepted', 'Move: result -> SUCCESS',
                       'FINISHED T1 SUCCEEDED RETURN_HOME delivered=true'], state)
        self.assertEqual((state.move, state.tree), ('SUCCESS', 'SUCCESS'))

    def test_unified_failure_active_cancel_and_queued_cancel(self):
        running = apply(['[job 2] START C -> A', 'Move: goal accepted'])
        self.assertIs(reduce_log(running, '[other] CANCELED while queued'), running)
        self.assertIs(reduce_log(running, 'EXISTING other SUCCEEDED'), running)
        self.assertEqual(reduce_log(running, '[job 2] CANCELING').tree, 'RUNNING')
        self.assertEqual(reduce_log(running, '[job 2] CANCELED GO_PICKUP delivered=false').tree, 'HALTED')
        self.assertEqual(reduce_log(running, 'FINISHED job 2 FAILED GO_PICKUP delivered=false').tree, 'FAILURE')
        self.assertEqual(reduce_log(running, 'FINISHED job 2 FAILED REPORT_SAVE_FAILED report=""').tree,
                         'FAILURE')

    def test_successful_run(self):
        state = apply(['Battery: 80.0% -> OK', 'Station: checking...',
                       'Station: request sent -> RUNNING', 'Station: station ready -> SUCCESS',
                       'Move: goal sent (-2, 1.5) -> RUNNING', 'Move: goal accepted',
                       'Tree status: RUNNING', 'Move: result -> SUCCESS', 'Tree status: SUCCESS'])
        self.assertEqual((state.battery, state.station, state.move, state.tree), ('SUCCESS',) * 4)

    def test_low_battery_halts_move(self):
        state = apply(['Battery: 80.0% -> OK', 'Station: checking...', 'Station: ready -> SUCCESS',
                       'Move: goal accepted', 'Tree status: RUNNING', 'Battery: 10.0% -> LOW',
                       'Move: halted', 'Move: cancel requested', 'Tree status: FAILURE'])
        self.assertEqual((state.battery, state.move, state.tree), ('FAILURE', 'HALTED', 'FAILURE'))
        state = apply(['Move: cancel accepted; waiting for final result',
                       'Move: final result after halt = CANCELED'], state)
        self.assertEqual((state.move, state.tree), ('HALTED', 'FAILURE'))
        self.assertIn('CANCELED', state.detail)

    def test_late_remote_success_does_not_rewrite_failed_tree(self):
        state = SceneState(move='HALTED', tree='FAILURE')
        state = reduce_log(state, 'Move: final result after halt = SUCCEEDED')
        self.assertEqual((state.move, state.tree), ('HALTED', 'FAILURE'))

    def test_late_goal_acceptance_does_not_restart_halted_or_failed_move(self):
        for move_status in ('HALTED', 'FAILURE'):
            state = SceneState(move=move_status, tree='FAILURE')
            self.assertIs(reduce_log(state, 'Move: goal accepted'), state)

    def test_timeout_followed_by_halt_preserves_failure(self):
        state = apply(['Move: goal accepted', 'Move: timeout -> FAILURE', 'Move: halted',
                       'Tree status: FAILURE', 'Move: final result after halt = CANCELED'])
        self.assertEqual((state.move, state.tree), ('FAILURE', 'FAILURE'))

    def test_restart_station_resets_previous_move_and_tree(self):
        state = SceneState(battery='SUCCESS', station='SUCCESS', move='SUCCESS', tree='SUCCESS')
        state = reduce_log(state, 'Station: checking...')
        self.assertEqual((state.battery, state.station, state.move, state.tree),
                         ('SUCCESS', 'RUNNING', 'IDLE', 'RUNNING'))

    def test_new_run_battery_can_arrive_first(self):
        state = SceneState(battery='FAILURE', station='SUCCESS', move='HALTED', tree='FAILURE')
        state = apply(['Battery: 80.0% -> OK', 'Station: checking...'], state)
        self.assertEqual((state.battery, state.station, state.move, state.tree),
                         ('SUCCESS', 'RUNNING', 'IDLE', 'RUNNING'))

    def test_low_battery_at_start_clears_previous_success(self):
        state = SceneState(battery='SUCCESS', station='SUCCESS', move='SUCCESS', tree='SUCCESS')
        state = apply(['Battery: 10.0% -> LOW', 'Tree status: FAILURE'], state)
        self.assertEqual((state.battery, state.station, state.move, state.tree),
                         ('FAILURE', 'IDLE', 'IDLE', 'FAILURE'))

    def test_shutdown_changes_only_running_tree(self):
        self.assertEqual(reduce_log(SceneState(tree='RUNNING'), 'Shutdown: requesting stop').tree, 'HALTED')
        self.assertEqual(reduce_log(SceneState(tree='SUCCESS'), 'Shutdown: requesting stop').tree, 'SUCCESS')

    def test_unknown_logs_are_ignored(self):
        state = SceneState()
        self.assertIs(reduce_log(state, 'arbitrary unrelated message'), state)

    def test_invalid_and_stale_battery_fail(self):
        for message in ['Battery data stale -> FAILURE', 'Invalid battery value -> FAILURE']:
            self.assertEqual(reduce_log(SceneState(), message).battery, 'FAILURE')


if __name__ == '__main__':
    unittest.main()
