"""Run NX3's existing 1.7B GGUF with the deployed parking system prompt."""
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SERVER = '/home/amov/Project/llama.cpp-master/build-nx1/bin/llama-server'
MODEL = '/home/amov/Models/Qwen3-1.7B-emerge-planner-v9/Qwen3-1.7B-emerge-planner-v9-Q8_0.gguf'
prompt = (ROOT/'system-prompt.txt').read_text().strip()
if not prompt:
    raise ValueError('Parking system prompt is empty.')
os.execv(SERVER, [SERVER, '-m', MODEL, '--host', '127.0.0.1', '--port', '18716',
    '--alias', 'qwen3-1.7b-v9', '-c', '4096', '-ngl', '99', '-t', '4',
    '--parallel', '1', '--reasoning', 'off', '--reasoning-format', 'deepseek',
    '--chat-template-file', str(ROOT/'parking-chat.jinja'),
    '--chat-template-kwargs', json.dumps({'enable_thinking': False, 'parking_prompt': prompt}),
    '--no-webui'])
