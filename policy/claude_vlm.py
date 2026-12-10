"""Claude as the VLM for Atlas, through the local Claude Code CLI (no API key, no paid API).

It exposes the small part of the OpenAI client that Atlas uses:
    client = ClaudeCLIClient()
    rsp = client.chat.completions.create(model=..., messages=[...], temperature=...)
    rsp.choices[0].message.content

OpenAI-style messages (text + base64 "image_url" parts) are turned into Claude content
blocks and sent to `claude -p --input-format stream-json`. Claude reads the images
directly, so no files or tools are involved.

Settings (environment variables):
    CLAUDE_VLM_MODEL    model id (default: claude-opus-5-5)
    CLAUDE_VLM_TIMEOUT  seconds per call (default: 300)
    CLAUDE_BIN          path to the claude executable (default: "claude")
"""

import json
import os
import re
import shutil
import subprocess
from types import SimpleNamespace

DEFAULT_MODEL = "claude-opus-5-5"
_DATA_URL = re.compile(r"^data:(?P<mime>[\w/+.-]+);base64,(?P<data>.+)$", re.S)


def _to_claude_blocks(content):
    """OpenAI message content (str or list of parts) -> Claude content blocks."""
    if isinstance(content, str):
        return [{"type": "text", "text": content}]
    blocks = []
    for part in content:
        kind = part.get("type")
        if kind == "text":
            blocks.append({"type": "text", "text": part["text"]})
        elif kind == "image_url":
            url = part["image_url"]["url"]
            m = _DATA_URL.match(url)
            if not m:
                raise ValueError("Only base64 data: URLs are supported for images")
            blocks.append({"type": "image",
                           "source": {"type": "base64", "media_type": m["mime"], "data": m["data"]}})
        else:
            raise ValueError(f"Unsupported content part: {kind}")
    return blocks


def _resolve_model(requested):
    # Atlas asks for "gpt-4.1" in its config. Anything that is not a Claude model is mapped to ours.
    env = os.environ.get("CLAUDE_VLM_MODEL")
    if env:
        return env
    if requested and str(requested).startswith("claude"):
        return requested
    return DEFAULT_MODEL


class _Completions:
    def create(self, model=None, messages=(), temperature=None, **_ignored):
        # temperature is not exposed by the CLI and is ignored.
        system = "\n\n".join(m["content"] if isinstance(m["content"], str) else
                             " ".join(p.get("text", "") for p in m["content"])
                             for m in messages if m["role"] == "system")
        turns = [m for m in messages if m["role"] != "system"]
        if not turns:
            raise ValueError("No user message")
        # Atlas sends a single user turn; earlier turns, if any, are folded into it as text.
        blocks = []
        for m in turns[:-1]:
            blocks.append({"type": "text", "text": f"[{m['role']}] " + (
                m["content"] if isinstance(m["content"], str) else "")})
        blocks += _to_claude_blocks(turns[-1]["content"])

        claude = os.environ.get("CLAUDE_BIN") or shutil.which("claude") or "claude"
        cmd = [claude, "-p",
               "--model", _resolve_model(model),
               "--input-format", "stream-json",
               "--output-format", "stream-json", "--verbose",
               "--tools", "",                 # pure question/answer: no tools
               "--strict-mcp-config",         # no MCP servers
               "--no-session-persistence"]
        if system:
            cmd += ["--system-prompt", system]
        line = json.dumps({"type": "user", "message": {"role": "user", "content": blocks}})
        proc = subprocess.run(cmd, input=line + "\n", capture_output=True, text=True,
                              timeout=float(os.environ.get("CLAUDE_VLM_TIMEOUT", 300)))

        text = None
        for out in proc.stdout.splitlines():
            try:
                ev = json.loads(out)
            except json.JSONDecodeError:
                continue
            if ev.get("type") == "result":
                if ev.get("is_error"):
                    raise RuntimeError(f"claude error: {ev.get('result')}")
                text = ev.get("result")
        if text is None:
            raise RuntimeError(f"claude returned no result (exit {proc.returncode}): {proc.stderr[-500:]}")
        return SimpleNamespace(choices=[SimpleNamespace(message=SimpleNamespace(content=text))])


class ClaudeCLIClient:
    def __init__(self, *args, **kwargs):
        self.chat = SimpleNamespace(completions=_Completions())
