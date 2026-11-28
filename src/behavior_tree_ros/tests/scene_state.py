"""Small teaching view inferred from known runner logs; not BT introspection."""
from dataclasses import dataclass, replace
import re


@dataclass(frozen=True)
class SceneState:
    battery: str = 'IDLE'
    station: str = 'IDLE'
    move: str = 'IDLE'
    tree: str = 'IDLE'
    detail: str = 'Waiting for runner logs'


def reduce_log(state, message):
    """Return display state. Ignore unknown messages and retain no raw log history."""
    # The unified server logs each executing order separately from queued orders.
    if message.startswith('['):
        if re.fullmatch(r'\[.+\] (?:INSPECTION START visits=\d+ -> HOME|START \S+ -> \S+)', message):
            return SceneState(tree='RUNNING', detail='Task started')
        if re.match(r'\[.+\] CANCELED \S+ (?:report|delivered)=', message):
            return replace(state, tree='HALTED', detail='Task canceled')
    if message.startswith('FINISHED '):
        # A completed navigation leg is insufficient. Wait for the order result.
        result = re.match(r'FINISHED .+ (SUCCEEDED|FAILED) \S+ (?:report|delivered)=', message)
        if result:
            if result[1] == 'SUCCEEDED':
                return replace(state, tree='SUCCESS', detail='Task succeeded')
            return replace(state, tree='FAILURE', detail='Task failed')

    if message == 'Waiting for battery...':
        return replace(state if state.tree == 'RUNNING' else SceneState(),
                       detail='Waiting for first battery message')

    battery = re.fullmatch(r'Battery: ([0-9.]+)% -> (OK|LOW)', message)
    battery_error = message in ('Battery data stale -> FAILURE', 'Invalid battery value -> FAILURE')
    if battery or battery_error:
        # A terminal tree no longer ticks: another battery check starts a new run.
        if state.tree in ('SUCCESS', 'FAILURE', 'HALTED'):
            state = SceneState()
        status = 'SUCCESS' if battery and battery[2] == 'OK' else 'FAILURE'
        detail = 'Battery ' + battery[1] + '%' if battery else 'Battery stale or invalid'
        return replace(state, battery=status, detail=detail)

    if message == 'Station: checking...':
        # Reset old navigation/overall results while preserving this run's battery check.
        return SceneState(battery=state.battery, station='RUNNING', tree='RUNNING', detail='Checking station')
    if message.startswith('Station:'):
        status = message.rsplit(' -> ', 1)[-1]
        if status in ('RUNNING', 'SUCCESS', 'FAILURE'):
            return replace(state, station=status, detail='Station ' + status)
        if message == 'Station: halted':
            return replace(state, station='HALTED', detail='Station check halted')

    if message.startswith('Move: goal sent '):
        return replace(state, move='RUNNING', detail='Navigating to goal')
    if message == 'Move: goal accepted':
        # A delayed acceptance can arrive after halt while cancellation is pending.
        if state.move in ('HALTED', 'FAILURE'):
            return state
        return replace(state, move='RUNNING', detail='Navigating to goal')
    if message.startswith('Move: distance remaining = '):
        # Navigation feedback does not change the result of a halted/finished node.
        return state
    if message in ('Move: result -> FAILURE', 'Move: timeout -> FAILURE',
                   'Move: navigation server unavailable', 'Move: goal rejected'):
        return replace(state, move='FAILURE', detail='Navigation failed')
    if message == 'Move: result -> SUCCESS':
        return replace(state, move='SUCCESS', detail='Goal reached')
    if message == 'Move: halted':
        status = 'FAILURE' if state.move == 'FAILURE' else 'HALTED'
        return replace(state, move=status, detail='Navigation interrupted')
    if message == 'Move: cancel requested':
        return replace(state, detail='Cancel requested; awaiting remote confirmation')
    if message == 'Move: cancel accepted; waiting for final result':
        return replace(state, detail='Cancel accepted; awaiting final result')
    if message == 'Move: cancel rejected; task end not confirmed':
        return replace(state, detail='Cancel rejected; task end NOT confirmed')
    if message.startswith('Move: final result after halt = '):
        outcome = message.rsplit(' = ', 1)[-1]
        if outcome in ('CANCELED', 'SUCCEEDED', 'ABORTED', 'UNKNOWN'):
            # Remote termination is separate from the tree outcome: never turn FAILURE green.
            return replace(state, detail='Remote final result after halt: ' + outcome)

    if message.startswith('Tree status: '):
        status = message.removeprefix('Tree status: ')
        if status in ('IDLE', 'RUNNING', 'SUCCESS', 'FAILURE'):
            return replace(state, tree=status)
    if message == 'Shutdown: requesting stop' and state.tree == 'RUNNING':
        return replace(state, tree='HALTED', detail='Runner stopping')
    if message == 'Shutdown: task end NOT confirmed':
        return replace(state, detail='WARNING: remote task end NOT confirmed')
    return state
