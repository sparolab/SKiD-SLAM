#!/usr/bin/env python3
"""town and city from one command (./skid run town, scripts/run/hercules_host.sh): what is started, in which order, and that only that is ended.
No docker, no simulator: a stand-in for the simulator's launch.sh with its agreed interface (--check, --version, READY in --out, TERM ends it) and a
stand-in for docker write what they are asked to a log.   python3 exploration/scripts/test/test_run_hercules_host.py"""
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))

LAUNCH = '''#!/usr/bin/env python3
import os, signal, sys, time
a = sys.argv[1:]; T = os.environ['T']; how = os.environ.get('SIM', 'ok')
def log(s): open(T + '/log', 'a').write('sim ' + s + '\\n')
if '--version' in a: print('stand-in 1'); sys.exit(0)
if '--check' in a:
    log('check'); time.sleep(float(os.environ.get('CHECK_S', 0)))
    if how == 'missing': print('MISSING the Unreal image: docker pull ...', file=sys.stderr); sys.exit(3)
    sys.exit(0)
def end(*_): log('TERM'); sys.exit(0)
signal.signal(signal.SIGTERM, end); log('start ' + ' '.join(a)); out = a[a.index('--out') + 1]; os.makedirs(out, exist_ok=True)
if how == 'dies_early': print('no GPU'); sys.exit(11)
if how == 'late': time.sleep(60)
time.sleep(.3); open(out + '/READY', 'w').write('0.3'); open(out + '/hub.json', 'w').write('{}'); log('ready')
t = time.time()
while how != 'dies_later' or time.time() - t < 2: time.sleep(.05)
print('Unreal died'); log('died'); sys.exit(10)
'''
DOCKER = '''#!/usr/bin/env python3
import os, re, signal, subprocess, sys, time
a = sys.argv[1:]; T = os.environ['T']
def log(s): open(T + '/log', 'a').write('docker ' + s + '\\n')
def put(f, s): open(T + '/' + f, 'w').write(s)
def get(f): return open(T + '/' + f).read() if os.path.exists(T + '/' + f) else ''
if a[0] == 'info': sys.exit(0)
for other in os.environ.get('OTHERS', '').split():   # containers of another user: they can be seen, and every other call is written down
    if other in a or (a[0] == 'ps' and '^%s$' % other in a[-1]):
        if a[0] == 'ps': print('abc'); sys.exit(0)
        if a[0] == 'inspect': print(os.environ.get('OTHER', '4242') if 'skid.user' in ' '.join(a) else 'true' if 'State' in ' '.join(a) else '/work=/home/other/_sim'); sys.exit(0)
        log("ON ANOTHER USER'S CONTAINER " + ' '.join(a)); sys.exit(1)
made = T + '/container'   # launch.sh removes what it made by a label of its own
if a[0] == 'ps' and 'hercules.made_by' in ' '.join(a): print('simid' if os.path.exists(made) and get('container') == a[-1].split('=')[-1] else ''); sys.exit(0)
if a[0] == 'rm' and a[-1] == 'simid': os.remove(made); log('sim container removed'); sys.exit(0)
if os.environ.get('HERC_CONTAINER', 'hercules-sim-%d' % os.getuid()) in a:   # the simulator's own container, asked by the real envs/hercules/sim/launch.sh; its process is this one
    sim, there = get('simpid'), os.path.exists(T + '/container')
    if a[0] == 'inspect': print('true'); sys.exit(0 if there else 1)
    if a[0] == 'run': time.sleep(float(os.environ.get('MAKE_S', 0))); put('container', next(x for x in a if x.startswith('hercules.made_by=')).split('=')[-1]); log('sim container made'); sys.exit(0)
    if a[0] == 'rm': os.path.exists(T + '/container') and os.remove(T + '/container'); log('sim container removed'); sys.exit(0)
    assert a[0] == 'exec', a
    if 'pgrep' in a: sim and a[-2] == '-f' and print(sim); sys.exit(0 if sim and a[-2] == '-f' else 1)
    if 'kill' in a: os.kill(int(a[-1]), signal.SIGTERM); sys.exit(0)
    if 'pkill' in a: sys.exit(1)
    def end(*_): put('simpid', ''); log('sim TERM'); sys.exit(0)
    signal.signal(signal.SIGTERM, end); put('simpid', str(os.getpid())); log('sim start ' + ' '.join(a))
    if os.environ.get('SIM') == 'dies_early': put('simpid', ''); sys.exit(11)
    out = a[a.index('--out') + 1].replace('/out/', os.environ['HERC_OUT'] + '/'); time.sleep(.3); open(out + '/READY', 'w').write('0.3'); log('sim ready')
    while True: time.sleep(.05)
if a[:2] == ['image', 'inspect']: sys.exit(1 if os.environ.get('NO_IMAGE') else 0)
if a[0] == 'ps': print('abc' if os.environ.get('NAME_TAKEN') else ''); sys.exit(0)
if a[:2] == ['run', '--rm']: a[-1] == '-u' and print(1000); sys.exit(1 if os.environ.get('OLD_IMAGE') and '-s' in a or os.environ.get('NOT_WRITABLE') and '-w' in a else 0)
if a[0] == 'run': log('run ' + ' '.join(a[1:])); print('stackid'); sys.exit(0)
if a[0] == 'stop': log('stop ' + (next((x.split('--name ')[1].split()[0] for x in open(T + '/log') if '--name ' in x), '?') if a[-1] == 'stackid' else a[-1])); sys.exit(0)
if a[0] == 'cp': log('cp ' + os.path.basename(a[-2])); sys.exit(0)
assert a[0] == 'exec', a
c = a[-1]
if 'exec roslaunch' in c:
    assert '-d' in a[:3], a
    log('roslaunch ' + c.split('roslaunch ')[1])
    if os.fork(): time.sleep(.1); sys.exit(0)
    os.setsid(); put('pid', str(os.getpid())); left = []; signal.signal(signal.SIGINT, lambda *_: left.append(1)); t = time.time(); stop = float(os.environ.get('RUN_S', 1))
    while not left and time.time() - t < stop: time.sleep(.05)
    time.sleep(float(os.environ.get('CLEAN_S', .3))); put('reason', 'reason=SIGINT' if left else 'reason=STOP=1000 s after the start'); log('stack ended'); put('pid', ''); os._exit(0)
def goes_on(): return bool(get('pid')) and os.path.exists('/proc/' + get('pid'))
if 'un_hercules' in c: time.sleep(float(os.environ.get('ASK_S', 0))); sys.exit(0 if goes_on() else 1)
if a[-1] == '/tmp/skid_run.pid': sys.exit(0 if get('pid') else 1)
if a[-1] == '/tmp/skid_run.log' and '-F' in a:
    put('viewer', str(os.getpid())); print('output of the stack', flush=True)
    while goes_on(): time.sleep(.1)
    sys.exit(0)
if 'kill -INT' in c: log('INT to the stack'); os.kill(int(get('pid')), signal.SIGINT)
elif 'sed' in a and c == '/tmp/skid_run.log': sys.stdout.write('' if os.environ.get('NO_FOLDER') else subprocess.run(a[a.index('sed'):-1], input=os.environ.get('RUN_LINE', 'x\\nRun: /skidpp_outputs/hercules_run_test\\n'), stdout=subprocess.PIPE, universal_newlines=True).stdout)
elif 'LAST_RUN' in c: log('ASKED FOR AN EARLIER RUN'); print('/skidpp_outputs/hercules_run_earlier')
elif 'tail' in a: print('last lines')
elif 'exit_reason' in c: print(re.sub('^reason=', '', get('reason')))
elif 'stuck_times' in c: sys.stdout.write(os.environ.get('STUCK', ''))
elif 'largest delay' in c: print(os.environ.get('DELAY', '0.02'))
'''


def run(scene='town', words=(), sig=None, after=0., group=False, kill_viewer=False, entry=('exploration/scripts/run/hercules_host.sh',), **env):
    t = tempfile.mkdtemp(prefix='herc_host_')
    os.makedirs(t + '/bin')
    for name, text in (('launch.sh', LAUNCH), ('bin/docker', DOCKER)):
        with open(t + '/' + name, 'w') as f:
            f.write(text)
        os.chmod(t + '/' + name, 0o755)
    e = {k: v for k, v in os.environ.items() if not k.startswith(('SKID_', 'HERC'))}
    e.update(T=t, skid_in_container='0', PATH=t + '/bin:' + e['PATH'], HERC_LAUNCH=t + '/launch.sh', HERC_OUT=t + '/sim', SKID_OUTPUTS=t + '/out', SKID_MIN_DISK_GB='0')
    e.update({k: str(v) for k, v in env.items()})
    e['PATH'] = e.pop('PATH_FIRST', t + '/bin') + ':' + e['PATH']
    p = subprocess.Popen(['bash', os.path.join(REPO, entry[0]), *entry[1:], *([scene] if scene else []), *words], env=e, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, universal_newlines=True, start_new_session=True, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.default_int_handler))
    if sig:
        deadline = time.time() + 90
        while time.time() < deadline and after not in (open(t + '/log').read() if os.path.exists(t + '/log') else ''):
            time.sleep(.05)
        time.sleep(.3)
        (os.killpg if group else os.kill)(p.pid, sig)
        if group:
            time.sleep(1)
            os.killpg(p.pid, sig)
    if kill_viewer:
        while not os.path.exists(t + '/viewer'):
            time.sleep(.05)
        os.kill(int(open(t + '/viewer').read()), signal.SIGKILL)
    out = p.communicate(timeout=240)[0]
    log = open(t + '/log').read().splitlines() if os.path.exists(t + '/log') else []
    alive = subprocess.run(['pgrep', '-f', t], stdout=subprocess.PIPE).stdout
    assert not alive, 'left running: %s' % alive
    return p.returncode, out, log


def real(**env):
    """The arguments of run() for the real launch.sh of envs/hercules/sim, over a folder that looks like a finished build and stand-ins for nvidia-smi and ss."""
    t = tempfile.mkdtemp(prefix='herc_real_'); sim = os.path.join(REPO, 'exploration/envs/hercules/sim'); os.makedirs(t + '/bin')
    for name, text in (('nvidia-smi', 'echo "stand-in GPU, 1"'), ('ss', 'echo "$SS"')):
        with open(t + '/bin/' + name, 'w') as f:
            f.write('#!/bin/bash\n' + text + '\n')
        os.chmod(t + '/bin/' + name, 0o755)
    blocks = 'HERCULES/Unreal/Environments/Blocks/'
    for f in (blocks + 'Plugins/AirSim/Binaries/Linux/libUnrealEditor-AirSim.so', blocks + 'Blocks.uproject', blocks + 'Binaries/Linux/libUnrealEditor-Blocks.so',
              'HERCULES/PythonClient/go2/go2_mujoco_bridge.py', 'go2/menagerie/go2.xml', 'go2/policies/robot_lab/policy.pt', 'vk/install/lib/libvulkan.so.1', 'tools/venv/bin/python'):
        os.makedirs(os.path.dirname(t + '/home/' + f), exist_ok=True)
        open(t + '/home/' + f, 'w').close()
    subprocess.check_call(['bash', '-c', 'S=$1; HERC_HOME=$2; . "$S/env.sh"; printf "simulator=%s\\npatches_sha256=%s\\nlibrary_sha256=%s\\nsources_sha256=%s\\n" '
                           '"$SIM_VERSION" "$(patches_sha)" "$(sha "$LIB")" "$(sources_sha)" > "$H/VERSION"', '-', sim, t + '/home'])
    return dict(dict(HERC_LAUNCH=sim + '/launch.sh', HERC_HOME=t + '/home', HERC_MIN_FREE_GB=0, SS='', PATH_FIRST=t + '/bin'), **env)


def order(log, *parts):
    i = -1
    for part in parts:
        i = next((k for k in range(i + 1, len(log)) if part in log[k]), None)
        assert i is not None, (part, log)


def none(log, *parts):
    assert not [x for x in log for p in parts if p in x], log


def test_a_run_from_start_to_stop():
    code, out, log = run()
    assert code == 0, out
    order(log, 'sim check', 'sim start', 'sim ready', 'docker run', 'roslaunch', 'stack ended', 'sim TERM', 'docker stop skid-hercules-%d' % os.getuid())
    none(log, 'INT to the stack')
    start = next(x for x in log if x.startswith('sim start'))
    for part in ('/maps/town.json', '/presets/noise_accbias0.json', '--seed 911', '--robot-bodies', '--max-rtf 0.15', '--scan-buffer-s 30',
                 '--lidar-drone channels=70,elev_min_deg=-52.38461538,elev_max_deg=52'):
        assert part in start, (part, start)
    assert 'mode:=exploration config:=town stop:=1000 seed:=911' in ' '.join(log)
    assert '--network host' in ' '.join(log) and 'docker cp hub.json' in log
    assert 'hercules_run_test' in out and 'TOO SLOW' not in out and 'at least 1.9 h' in out and 'syntax error' not in out, out


def test_a_run_that_ended_with_a_stuck_drone_says_so_first():
    said = 'THE RUN ENDED WHILE THE DRONE WAS STUCK, since 473 s'
    code, out, _ = run(STUCK=said + '\n')
    assert code == 0 and said in out and out.index(said) < out.index('ended: '), out
    assert 'STUCK' not in run()[1]


def test_city_with_other_stop_seed_and_speed():
    code, out, log = run('city', ('stop:=200', 'seed:=5', 'rerun:=true'), HERCULES_MAX_RTF='0.1')
    assert code == 0, out
    text = ' '.join(log)
    assert '/maps/city.json' in text and '--seed 5' in text and '--max-rtf 0.1 ' in text
    assert 'config:=city stop:=200 seed:=5 rerun:=true' in text


def test_ctrl_c_and_term_end_the_stack_then_the_simulator():
    for sig, want in ((signal.SIGINT, 130), (signal.SIGTERM, 143)):
        code, out, log = run(sig=sig, after='roslaunch', RUN_S=60)
        assert code == want, out
        order(log, 'roslaunch', 'INT to the stack', 'stack ended', 'sim TERM', 'docker stop')


def test_the_docker_client_does_not_decide():
    """Ctrl-C in a terminal ends every docker client of its group; a client can also be killed alone. Neither is the end of the run."""
    code, out, log = run(sig=signal.SIGINT, after='roslaunch', group=True, RUN_S=60, CLEAN_S=2)   # to the whole group, as a terminal does, and once more during the clean-up
    assert code == 130 and 'ended: SIGINT' in out, out
    order(log, 'roslaunch', 'INT to the stack', 'stack ended', 'sim TERM', 'docker stop')
    code, out, log = run(sig=signal.SIGINT, after='roslaunch', group=True, RUN_S=60, ASK_S=1.5)   # it comes while the script asks whether the run goes on
    assert code == 130 and 'ending the stack' in out and 'ended: SIGINT' in out and 'results: ' in out, out
    code, out, log = run(kill_viewer=True, RUN_S=6)
    assert code == 0 and 'the display of the stack' in out and 'the run goes on' in out, out
    order(log, 'roslaunch', 'stack ended', 'sim TERM', 'docker stop')
    none(log, 'INT to the stack')


def test_an_end_before_the_run_folder_leaves_earlier_runs_alone():
    for kw in (dict(RUN_S='.1'), dict(sig=signal.SIGINT, after='roslaunch', RUN_S='60')):
        code, out, log = run(NO_FOLDER='1', **kw)
        assert code == (130 if 'sig' in kw else 1) and 'ended before a run folder was made' in out and 'hercules_run_' not in out and 'ended: ' not in out, out
        none(log, 'docker cp', 'EARLIER RUN')
        order(log, 'sim TERM', 'docker stop')


def test_a_run_in_a_folder_of_its_own_choice():
    code, out, log = run(words=('output_dir:=/skidpp_outputs/sub/two',), RUN_LINE='Run: /skidpp_outputs/sub/two/hercules_run_a1B2c3\n')
    assert code == 0 and 'ended: STOP=' in out and '/sub/two/hercules_run_a1B2c3, simulator' in out, out
    code, out, log = run(RUN_LINE='Run: hercules_run_a1\nRun: /skidpp_outputs/other_run\n')   # not a folder of a run
    assert code == 1 and 'no result' in out, out
    none(log, 'docker cp')


def test_ctrl_c_during_the_checks():
    code, out, log = run(sig=signal.SIGINT, after='sim check', CHECK_S=2)
    assert code == 130, out
    none(log, 'sim start', 'docker run')


def test_ctrl_c_before_the_simulator_is_ready():
    code, out, log = run(sig=signal.SIGINT, after='sim start', SIM='late')
    assert code == 130, out
    order(log, 'sim start', 'sim TERM')
    none(log, 'docker run', 'roslaunch', 'docker stop')


def test_the_simulator_dies_before_ready():
    code, out, log = run(SIM='dies_early')
    assert code == 1 and 'exit code 11' in out and 'no GPU' in out, out
    none(log, 'docker run', 'docker stop')


def test_the_simulator_is_too_late():
    code, out, log = run(SIM='late', HERCULES_READY_TIMEOUT_S=2)
    assert code == 1 and 'not ready within 2 s' in out, out
    order(log, 'sim start', 'sim TERM')
    none(log, 'docker run')


def test_the_simulator_dies_during_the_run():
    code, out, log = run(SIM='dies_later', RUN_S=60)
    assert code == 1 and 'ended during the run' in out and 'Unreal died' in out, out
    order(log, 'roslaunch', 'sim died', 'INT to the stack', 'stack ended', 'docker stop')
    none(log, 'sim TERM')


def test_everything_missing_is_said_at_once_and_nothing_starts():
    code, out, log = run(SIM='missing', NO_IMAGE=1, NAME_TAKEN=1, HERCULES_PRESET='none_such')
    assert code == 2
    for part in ('MISSING the image skid-slam:exploration', 'MISSING a free container name', 'MISSING the noise preset none_such', 'MISSING the Unreal image'):
        assert part in out, (part, out)
    none(log, 'sim start', 'docker run', 'docker stop')
    code, out, log = run(OLD_IMAGE=1)
    assert code == 2 and 'MISSING the scene town in the image' in out and '--rebuild' in out, out
    none(log, 'sim start', 'docker run')
    code, out, log = run(NOT_WRITABLE=1)
    assert code == 2 and 'MISSING write access to' in out and 'uid 1000' in out, out
    none(log, 'sim start', 'docker run')
    code, out, log = run(HERC_LAUNCH='/nowhere/launch.sh')
    assert code == 2 and "MISSING the HERCULES simulator's start script" in out, out


def test_a_slow_machine_is_told():
    code, out, log = run(DELAY='0.7')
    assert code == 0 and 'THIS MACHINE WAS TOO SLOW' in out and 'HERCULES_MAX_RTF=0.1' in out, out


def test_the_real_launch_script_from_start_to_stop():
    code, out, log = run(**real())
    assert code == 0 and 'simulator=3' in out, out
    order(log, 'sim container made', 'sim start', 'sim ready', 'docker run', 'roslaunch', 'stack ended', 'sim TERM', 'sim container removed', 'docker stop skid-hercules-%d' % os.getuid())
    start = next(x for x in log if 'sim start' in x)
    for part in ('--out /out/town_', '/map.json', '/noise_preset.json', '--seed 911', '--robot-bodies', '--max-rtf 0.15', '--scan-buffer-s 30', '--lidar-drone channels=70,'):
        assert part in start, (part, start)


def test_the_real_launch_script_at_ctrl_c():
    for after, env in (('sim container made', {}), ('sim start', {}), ('roslaunch', dict(RUN_S=60))):
        code, out, log = run(sig=signal.SIGINT, after=after, **real(**env))
        assert code == 130, out
        order(log, 'sim container made', 'sim container removed')


def test_the_real_launch_script_names_what_is_missing():
    code, out, log = run(**real(HERC_HOME='/nowhere', SS='LISTEN 0 5 0.0.0.0:41451 0.0.0.0:*'))
    assert code == 2 and 'run build.sh' in out and 'port 41451 in use' in out and 'MISSING something of the simulator' in out, out
    none(log, 'sim container made', 'docker run')
    code, out, log = run(**real(SIM='dies_early'))
    assert code == 1 and 'exit code 11' in out and 'go2.log' in out, out
    order(log, 'sim start', 'sim container removed')
    none(log, 'docker run', 'docker stop')


def test_settings_of_the_host_go_into_the_run():
    no = 'SKID' + '_NOT_THERE'   # not a known option
    code, out, log = run(words=('--dry-run',), SKID_MATCHER='inlier', **{no: '1'})
    line = next(x for x in out.splitlines() if 'docker exec' in x)
    assert code == 0 and '-e SKID_MATCHER=inlier' in line and 'SKID_OUTPUTS' not in line and 'NOT_THERE' not in line and no + ' is not a setting' in out, out


def test_two_people_do_not_touch_each_other():
    u = os.getuid()
    others = 'skid-hercules-4242 hercules-sim-4242 skid-exploration-4242'
    code, out, log = run(**real(OTHERS=others))   # accounts of their own: nothing to set
    assert code == 0, out
    order(log, 'sim container made', 'roslaunch', 'sim container removed', 'docker stop skid-hercules-%d' % u)
    none(log, 'ANOTHER USER')
    others = 'skid-hercules-anna hercules-sim-anna skid-exploration-anna'
    for env, name in ((dict(SKID_USER='bert'), 'skid-hercules-bert'), ({}, 'skid-hercules-%d' % u)):   # one account
        code, out, log = run(**real(OTHERS=others, OTHER='anna', **env))
        assert code == 0 and '--name ' + name in ' '.join(log), out
        none(log, 'ANOTHER USER')
    code, out, log = run(sig=signal.SIGINT, after='roslaunch', **real(OTHERS=others, OTHER='anna', SKID_USER='bert', RUN_S=60))
    assert code == 130, out
    none(log, 'ANOTHER USER')
    code, out, log = run(**real(OTHERS=others, OTHER='anna', SKID_USER='bert', SS='LISTEN 0 5 127.0.0.1:41451 0.0.0.0:*'))   # the other simulator runs
    assert code == 2 and 'port 41451 in use' in out, out
    none(log, 'ANOTHER USER', 'made', 'docker run', 'docker stop')
    for owner, part in (('anna', 'belongs to somebody else'), ('', 'If it is yours'), (str(u), 'If it is yours')):   # the same name on purpose
        code, out, log = run(OTHERS='x-hercules', OTHER=owner, SKID_CONTAINER='x')
        assert code == 2 and part in out, out
        assert 'docker rm' not in out or 'If it is yours' in out, out
        none(log, 'ANOTHER USER', 'sim start', 'docker run')


def test_town_beside_the_container_of_the_gazebo_scenes():
    for env in (dict(SKID_CONTAINER='mine'), {}):   # it stays after ./skid run campus, and a run may go on in it
        gazebo = env.get('SKID_CONTAINER') or 'skid-exploration-%d' % os.getuid()
        code, out, log = run(OTHERS=gazebo, OTHER=str(os.getuid()), **env)
        assert code == 0, out
        assert '--name %s ' % ('mine-hercules' if env else 'skid-hercules-%d' % os.getuid()) in ' '.join(log), log
        none(log, 'ANOTHER USER')


def test_wrong_words():
    for scene, words, part in (('campus', (), 'not a HERCULES scene'), ('town', ('stop:=ten',), 'not a whole number'), ('town', ('city',), 'one scene at a time')):
        code, out, log = run(scene, words)
        assert code == 2 and part in out, out
        assert not log


def test_skid_run_hands_over():
    code, out, log = run('town', ('stop:=300',), entry=('skid', 'run'))
    assert code == 0, out
    assert [x for x in log if x == 'sim check'] == ['sim check']
    order(log, 'sim start', 'docker run', 'config:=town stop:=300 seed:=911', 'sim TERM', 'docker stop')
    code, out, log = run('town', ('--dry-run',), entry=('skid', 'run'))
    assert code == 0 and '+ docker run' in out, out
    none(log, 'sim start', 'docker run')


def main():
    """without a name: every test, each in a process of its own, six at a time; with names: these, one after the other"""
    tests = {n: f for n, f in globals().items() if n.startswith('test_')}
    if len(sys.argv) > 1:
        for name in sys.argv[1:]:
            tests[name]()
        return 0

    def one(name):
        p = subprocess.run([sys.executable, os.path.abspath(__file__), name], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
        print('ok ' + name if p.returncode == 0 else 'FAIL %s\n%s' % (name, p.stdout), flush=True)
        return p.returncode != 0
    with ThreadPoolExecutor(6) as pool:
        return int(any(list(pool.map(one, sorted(tests)))))


if __name__ == '__main__':
    sys.exit(main())
