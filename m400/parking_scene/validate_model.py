"""Run real model decisions against isolated worlds, with no search fallback."""
import argparse
from datetime import datetime
import json
from pathlib import Path
from time import monotonic

from agent import ModelDecisionError, QwenAgent
from world import ParkingWorld


def run_case(agent, target, seed, log, max_rounds=60):
    world = ParkingWorld(seed)
    generation = world.start(target, 'qwen')
    started = monotonic()
    records, stalled = [], 0
    for index in range(max_rounds):
        observation = world.model_view()
        before = (len(world.observed), round(world.distance, 1))
        record = {'round': index + 1, 'input': observation}
        world.decisions.append(record)
        call_started = monotonic()
        try:
            reply = agent.decide(observation)
            record.update(payload=reply.payload, raw=reply.raw,
                          decision=reply.decision, seconds=reply.seconds, usage=reply.usage,
                          timings=reply.timings, thinking_used=reply.thinking_used)
            try:
                world.command(reply.decision['action'], reply.decision['vehicle_id'], generation)
                while world.motion or world.hold:
                    world.tick(.1)
            except ValueError as error:
                world.feedback = record['error'] = str(error)
        except ModelDecisionError as error:
            record.update(raw=error.raw, payload=error.payload, seconds=error.seconds,
                          error=str(error))
            world.phase = 'error'
            world.feedback = str(error)
        except (OSError, ValueError, KeyError, TypeError) as error:
            record['error'] = str(error)
            record['seconds'] = round(monotonic()-call_started, 3)
            world.phase = 'error'
            world.feedback = str(error)
        record['after'] = {'phase': world.phase, 'observed': world.model_view()['observed'],
                           'pose': dict(world.pose), 'feedback': world.feedback}
        records.append(record)
        log.write(json.dumps({'target': target, 'seed': seed, **record}, ensure_ascii=False) + '\n')
        log.flush()
        print(json.dumps({'target': target, 'seed': seed, 'round': index + 1,
                          'decision': record.get('decision'), 'error': record.get('error'),
                          'seen': len(world.observed)}, ensure_ascii=False), flush=True)
        if world.phase != 'running':
            break
        after = (len(world.observed), round(world.distance, 1))
        stalled = stalled + 1 if before == after else 0
        if stalled >= 3:
            world.phase = 'error'
            world.feedback = '连续3轮没有有效移动或新观测。'
            break
    if world.phase == 'running':
        world.phase = 'error'
        world.feedback = '超过决策轮数上限。'
    return {'target': target, 'seed': seed, 'phase': world.phase, 'verdict': world.verdict,
            'rounds': len(records), 'seen': len(world.observed),
            'distance_m': round(world.distance, 1), 'wall_seconds': round(monotonic()-started, 3),
            'feedback': world.feedback, 'records': records}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--model-config', type=Path, default=Path(__file__).parent/'model-config.json')
    parser.add_argument('--model-url')
    parser.add_argument('--model-name')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    output = args.output or Path(__file__).parent/'reports'/('real-model-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'.json')
    output.parent.mkdir(parents=True, exist_ok=True)
    config = json.loads(args.model_config.read_text()) if args.model_config.is_file() else {}
    model_url = args.model_url or config.get('url', 'http://127.0.0.1:18714')
    model_name = args.model_name or config.get('model', 'qwen3-1.7b-v9')
    agent = QwenAgent(model_url, model_name, config.get('label', 'Qwen'), config.get('thinking'))
    if not agent.health():
        raise RuntimeError('指定模型未连接。')
    report = {'model': model_name, 'url': model_url, 'thinking': agent.thinking,
              'simulation_time_accelerated': True, 'model_inference_is_real': True, 'cases': []}
    with output.with_suffix('.jsonl').open('w') as log:
        for target, seed in [('苏B000007', None), ('苏B000007', 37), ('苏A000008', 23), ('苏B000011', 37)]:
            report['cases'].append(run_case(agent, target, seed, log))
            output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(str(output.resolve()), flush=True)


if __name__ == '__main__':
    main()
