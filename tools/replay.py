"""Replay preprocessed simulation input with the frozen frontend. Requires a sourced ROS workspace."""
import argparse, json, os, subprocess, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='directory containing cloud.bin and imu.bin')
    parser.add_argument('observations', type=Path, help='leg observations_l1.bin')
    parser.add_argument('output', type=Path, help='new output directory')
    parser.add_argument('--open-rate', action='store_true', help='exploratory ablation only')
    args = parser.parse_args()
    inp, leg, out = (p.resolve() for p in (args.input, args.observations, args.output))
    for f in [inp/'cloud.bin', inp/'imu.bin', leg]:
        if not f.is_file():
            parser.error(f'Missing {f}')
    from ament_index_python.packages import get_package_prefix
    sys.path.insert(0, str(ROOT/'src/fast_lio'))
    from vqf_side import side
    exe = Path(get_package_prefix('fast_lio'))/'lib/fast_lio/fastlio_mapping'
    cfg = json.loads((ROOT/'tools/frontend.json').read_text())
    mode = cfg['mode'] + ('openrate' if args.open_rate else '')
    env = dict(os.environ, **cfg['controls'])
    env.update(Q_HORIZONTAL='s', ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=str(out/'ros'), D_MODE=mode, E_MODE=mode,
               D_DIR=str(out), D_AUDIT='1', F_VARIANT=mode[3:], E_VQF=str(out/'vqf.bin'))
    out.mkdir(parents=True, exist_ok=False)
    side(inp, out)
    params = cfg['args']
    params.update({'research.input':str(inp), 'research.output':str(out),
                   'research.observations':str(leg), 'leg_fusion.csv_path':str(out/'fusion.csv')})
    cmd = [str(exe), '--ros-args', '--params-file', str(ROOT/'tools/go2_l1.yaml')]
    for key, val in params.items():
        cmd += ['-p', key+':='+(val if isinstance(val, str) else json.dumps(val, separators=(',',':')))]
    subprocess.run(cmd, env=env, check=True)

if __name__ == '__main__':
    main()
