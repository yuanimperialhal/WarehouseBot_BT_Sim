"""Check the learner's callback scheduling experiment, including mode validation."""
import os
import re
import subprocess
import sys
import tempfile

binary, mode = sys.argv[1:3]
modes = ('single', 'multi_same', 'multi_split', 'invalid')
with tempfile.TemporaryDirectory(prefix='bt-executor-') as logs:
    env = dict(os.environ, ROS_DOMAIN_ID=str(221 + modes.index(mode)),
               ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=logs, RCUTILS_COLORIZED_OUTPUT='0')
    result = subprocess.run([binary, '--ros-args', '-p', 'mode:=' + mode],
                            capture_output=True, text=True, env=env, timeout=10)
    output = result.stdout + result.stderr
    print(output)
    if mode == 'invalid':
        assert result.returncode == 1 and 'Unknown mode:' in output
    else:
        assert result.returncode == 0 and 'Experiment finished' in output
        counts = re.findall(r'SLOW end: fast callbacks during wait = (\d+)', output)
        assert len(counts) == 1, 'Slow callback must execute once'
        count = int(counts[0])
        assert count >= 3 if mode == 'multi_split' else count == 0
        assert output.count('FAST tick=') >= 4
    print('PASS:', mode)
