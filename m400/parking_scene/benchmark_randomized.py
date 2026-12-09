"""Measure device planning calls in independently shuffled parking worlds."""
import argparse
from contextlib import redirect_stdout
from datetime import datetime
import hashlib
import io
import json
from pathlib import Path
import random
from statistics import mean, median
from zoneinfo import ZoneInfo

from agent import PROMPT, QwenAgent
from validate_model import run_case
from world import ParkingWorld


ROOT = Path(__file__).resolve().parent


def now():
    return datetime.now(ZoneInfo('Asia/Shanghai')).isoformat()


def summarize(cases):
    requests = [r['seconds'] for c in cases for r in c['records']]
    task_totals = [sum(r['seconds'] for r in c['records']) for c in cases]
    server_steps = [r['server_inference_seconds'] for c in cases for r in c['records']
                    if r.get('server_inference_seconds') is not None]
    result = {
        'completed_experiments': len(cases),
        'successful_experiments': sum(c['phase'] == 'succeeded' for c in cases),
        'total_steps': len(requests),
        'request_time': {
            'total_seconds': sum(requests),
            'task_mean_seconds': mean(task_totals),
            'task_median_seconds': median(task_totals),
            'step_mean_seconds': mean(requests),
            'step_median_seconds': median(requests),
        },
        'server_timed_steps': len(server_steps),
    }
    if len(server_steps) == len(requests):
        server_tasks = [sum(r['server_inference_seconds'] for r in c['records']) for c in cases]
        result['server_inference_time'] = {
            'total_seconds': sum(server_steps),
            'task_mean_seconds': mean(server_tasks),
            'task_median_seconds': median(server_tasks),
            'step_mean_seconds': mean(server_steps),
            'step_median_seconds': median(server_steps),
        }
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--count', type=int, default=20)
    parser.add_argument('--target', default='苏B000007')
    parser.add_argument('--config', type=Path, default=ROOT/'model-config.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.count <= 1000000:
        raise ValueError('Experiment count out of range.')
    config = json.loads(args.config.read_text())
    agent = QwenAgent(config['url'], config['model'], config['label'], config['thinking'])
    if not agent.health():
        raise RuntimeError(config['label']+' is unavailable.')
    seeds = random.SystemRandom().sample(range(1000000), args.count)
    layouts = []
    for seed in seeds:
        world = ParkingWorld(seed)
        plates = [[car['id'], car['plate']] for car in world.cars]
        layouts.append({
            'seed': seed,
            'plates': plates,
            'layout_sha256': hashlib.sha256(json.dumps(plates, ensure_ascii=False).encode()).hexdigest(),
            'target_vehicle_id': next(c['id'] for c in world.cars if c['plate'] == args.target),
        })
    assert len({layout['layout_sha256'] for layout in layouts}) == args.count
    report = {
        'status': 'running', 'started_at': now(), 'requested_experiments': args.count,
        'target': args.target, 'model': config['model'], 'model_host': config['ssh_host'],
        'model_label': config['label'],
        'url': config['url'], 'thinking': agent.thinking,
        'system_prompt_sha256': hashlib.sha256(PROMPT.encode()).hexdigest(),
        'execution': 'serial', 'simulation_time_accelerated': True,
        'model_inference_is_real': True,
        'shuffle_policy': 'Independent permutations within each lot; A01 remains 苏A000001, matching scene rules.',
        'request_time_definition': 'Sum of model HTTP call durations; excludes simulated motion, hovering, scene updates and file output; includes SSH and HTTP overhead.',
        'server_time_definition': 'Sum of llama.cpp timings.prompt_ms and timings.predicted_ms; excludes flight and HTTP/SSH overhead.',
        'cache_policy': 'Existing model process and normal prompt cache retained; no restart or cache reset between experiments.',
        'planned_layouts': layouts, 'cases': [],
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)

    def save():
        temporary = args.output.with_suffix('.tmp')
        temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
        temporary.replace(args.output)

    save()
    with args.output.with_suffix('.steps.jsonl').open('w') as log:
        for index, layout in enumerate(layouts, 1):
            with redirect_stdout(io.StringIO()):
                case = run_case(agent, args.target, layout['seed'], log)
            case['experiment'] = index
            case['layout'] = layout
            for record in case['records']:
                timings = record.get('timings') or {}
                record['server_inference_seconds'] = (
                    (timings['prompt_ms']+timings['predicted_ms'])/1000
                    if all(type(timings.get(key)) in (int, float) for key in ('prompt_ms', 'predicted_ms'))
                    else None)
            case['total_request_seconds'] = sum(r['seconds'] for r in case['records'])
            case['mean_step_request_seconds'] = case['total_request_seconds']/case['rounds']
            server_times = [r['server_inference_seconds'] for r in case['records']]
            if all(value is not None for value in server_times):
                case['total_server_inference_seconds'] = sum(server_times)
            report['cases'].append(case)
            report['summary'] = summarize(report['cases'])
            report['updated_at'] = now()
            save()
            print(json.dumps({
                'experiment': index, 'of': args.count, 'seed': layout['seed'],
                'target_vehicle_id': layout['target_vehicle_id'], 'phase': case['phase'],
                'steps': case['rounds'], 'request_seconds': round(case['total_request_seconds'], 3),
                'server_inference_seconds': round(case['total_server_inference_seconds'], 3)
                    if 'total_server_inference_seconds' in case else None,
            }, ensure_ascii=False), flush=True)
    report['status'] = 'complete'
    report['completed_at'] = now()
    save()
    print(json.dumps(report['summary'], ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
