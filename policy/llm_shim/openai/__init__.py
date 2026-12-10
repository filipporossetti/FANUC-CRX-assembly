"""Stand-in for the `openai` package so Atlas uses Claude (local CLI) instead of GPT.

policy/run_detection.py puts policy/llm_shim first on PYTHONPATH, so Atlas'
`import openai; openai.OpenAI()` gets the Claude client below. Atlas' own code is unchanged.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from claude_vlm import ClaudeCLIClient as OpenAI  # noqa: E402

__all__ = ["OpenAI"]
