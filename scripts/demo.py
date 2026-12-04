#!/usr/bin/env python3
"""Start the research-station showcase with a read-only or AI dashboard."""
import argparse
from getpass import getpass
import json
import math
import os
from pathlib import Path
import re
import sys

from ai_model import DEEPSEEK_BASE, ModelError, settings
from webots_overlays import CAMERA_LAYOUTS

ROOT = Path(__file__).resolve().parents[1]
LOCAL_CONFIG = ROOT / 'config/demo-ai.local.json'
CONFIG_FIELDS = {'base_url': 'BASE_URL', 'model': 'MODEL', 'provider': 'PROVIDER',
                 'timeout': 'TIMEOUT', 'extra_body': 'EXTRA_BODY',
                 'reasoning_passthrough': 'REASONING_PASSTHROUGH'}


def configure_api(path, *, base_url=None, model=None):
    try:
        data = json.loads(path.read_text(encoding='utf-8')) if path else {}
    except json.JSONDecodeError as error:
        raise ValueError(f'模型配置不是有效 JSON（第 {error.lineno} 行，第 {error.colno} 列）。') from None
    except UnicodeError:
        raise ValueError('模型配置须使用 UTF-8 编码。') from None
    except OSError:
        raise ValueError('无法读取模型配置文件。请检查 --config 路径和文件读取权限。') from None
    if not isinstance(data, dict) or set(data) - CONFIG_FIELDS.keys() - {'api_key_env'}:
        raise ValueError('模型配置字段无效。请使用 config/demo-ai.example.json 中的字段；密钥由终端或环境变量提供。')
    key_env = data.get('api_key_env', 'QUADRUPED_AI_API_KEY')
    if not isinstance(key_env, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*', key_env):
        raise ValueError('api_key_env 须填写环境变量名，例如 DEEPSEEK_API_KEY。')
    for key, suffix in CONFIG_FIELDS.items():
        if key not in data:
            continue
        value = data[key]
        if key == 'extra_body' and isinstance(value, dict):
            value = json.dumps(value)
        elif key == 'reasoning_passthrough' and isinstance(value, bool):
            value = str(int(value))
        elif key == 'timeout' and type(value) in (int, float):
            value = str(value)
        elif key in ('base_url', 'model', 'provider') and isinstance(value, str):
            value = value.strip()
        else:
            raise ValueError(f'模型配置字段 {key} 的数据类型错误，请参考 config/demo-ai.example.json。')
        name = 'QUADRUPED_AI_'+suffix
        if not os.environ.get(name, '').strip() and value:
            os.environ[name] = value
    if base_url is not None:
        os.environ['QUADRUPED_AI_BASE_URL'] = base_url
    if model is not None:
        os.environ['QUADRUPED_AI_MODEL'] = model
    provider = os.environ.get('QUADRUPED_AI_PROVIDER', '').strip()
    custom_target = any(os.environ.get(name, '').strip() for name in ('QUADRUPED_AI_BASE_URL', 'QUADRUPED_AI_MODEL'))
    if provider in ('', 'auto') and not custom_target:
        os.environ['QUADRUPED_AI_BASE_URL'] = DEEPSEEK_BASE

    supplied_key = os.environ.pop(key_env, None) if key_env != 'QUADRUPED_AI_API_KEY' else None
    if supplied_key and not os.environ.get('QUADRUPED_AI_API_KEY', '').strip():
        os.environ['QUADRUPED_AI_API_KEY'] = supplied_key
    _, _, key, _, _, _ = settings(require_key=False)
    if not key and sys.stdin.isatty():
        try:
            os.environ['QUADRUPED_AI_API_KEY'] = getpass('AI API Key（隐藏输入）: ')
        except (EOFError, KeyboardInterrupt):
            raise ValueError('已取消密钥输入。可重新运行，或设置 QUADRUPED_AI_API_KEY。') from None
    return settings()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ai', choices=('mock', 'api', 'off'), default='mock')
    parser.add_argument('--config', type=Path, help='API profile without a key; defaults to config/demo-ai.local.json')
    parser.add_argument('--base-url', help='Override the API service base URL')
    parser.add_argument('--model', help='Override the API model name')
    parser.add_argument('--check-api-config', action='store_true', help='Check API settings locally, without Webots or a network request')
    parser.add_argument('--seed', type=int, default=42)
    scene = parser.add_mutually_exclusive_group()
    scene.add_argument('--classic-look', action='store_true', help='Use the original research station presentation')
    scene.add_argument('--earthquake', action='store_true', help='Use the expanded earthquake research station')
    parser.add_argument('--headless', action='store_true', help='Fast Webots with a loopback dashboard')
    parser.add_argument('--camera', choices=CAMERA_LAYOUTS, default='primary',
                        help='Initial Webots RGB overlays (default: primary robot)')
    parser.add_argument('--timeout', type=float, default=1450)
    parser.add_argument('--keep-view', type=float, default=0, help='Keep the dashboard after a headless run')
    parser.add_argument('--live-port', type=int, default=0)
    parser.add_argument('--results', type=Path)
    args = parser.parse_args()
    if args.ai != 'api' and (args.config or args.base_url is not None or args.model is not None or args.check_api_config):
        parser.error('--config, --base-url, --model and --check-api-config require --ai api')
    if any(value is not None and not value.strip() for value in (args.base_url, args.model)):
        parser.error('--base-url 和 --model 需要非空值。')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be a finite positive number')
    if args.ai == 'api':
        try:
            configure_api(args.config or (LOCAL_CONFIG if LOCAL_CONFIG.exists() else None),
                          base_url=args.base_url, model=args.model)
        except (ModelError, ValueError) as error:
            detail = error.detail if isinstance(error, ModelError) else str(error)
            parser.error(detail+' 参见 docs/USAGE.md。')
        if args.check_api_config:
            print('模型配置通过本地检查。账户鉴权将在浏览器发送第一条消息时验证。')
            return

    fleet = 'disaster-quake' if args.earthquake else 'disaster-showcase'
    command = [sys.executable, str(ROOT/'scripts/run.py'), '--map', 'team', '--mode', 'coop',
               '--fleet', fleet, '--seed', str(args.seed),
               '--timeout', str(args.timeout), '--live-port', str(args.live_port), '--live', '--camera', args.camera]
    if args.headless:
        command += ['--headless', '--keep-view', str(args.keep_view)]
    else:
        command += ['--realtime', '--hold']
    if args.ai != 'off':
        command += ['--ai', args.ai]
    if args.classic_look:
        command += ['--classic-look']
    if args.results:
        command += ['--results', str(args.results)]
    os.execv(sys.executable, command)


if __name__ == '__main__':
    main()
