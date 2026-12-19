"""Preserve visible chat messages, original brief, and a project inventory locally.

The archive stays under ignored output/. It deliberately excludes private
reasoning and system/developer messages. Large flight captures remain in their
original folders and are indexed, not duplicated or compressed by this tool.
"""
import argparse
import base64
import hashlib
import json
import os
import re
import shutil
import zipfile
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--chat-log", type=Path, required=True)
    parser.add_argument("--original-prompt", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    destination = args.output.resolve()
    destination.mkdir(parents=True, exist_ok=True)
    messages = []
    tool_records = []
    excluded_tool_calls = set()
    malformed = 0
    with args.chat_log.open(encoding="utf-8") as stream:
        for line in stream:
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                malformed += 1
                continue
            payload = record.get("payload", {})
            if record.get("type") == "response_item" and payload.get("type") in (
                    "function_call", "function_call_output", "custom_tool_call", "custom_tool_call_output"):
                if payload["type"] in ("function_call", "custom_tool_call"):
                    name = payload.get("name", "")
                    code = payload.get("input", payload.get("arguments", ""))
                    sidebar = (name.endswith(("__list_threads", "__read_thread")) or
                               re.search(r"\btools\.mcp__codex_app__(?:list_threads|read_thread)\s*\(", str(code)))
                    if sidebar and payload.get("call_id") is not None:
                        excluded_tool_calls.add(payload.get("call_id"))
                tool_records.append(record)
            if (record.get("type") == "response_item" and payload.get("type") == "message"
                    and payload.get("role") in ("user", "assistant")
                    and payload.get("channel") in (None, "commentary", "final")
                    and payload.get("phase") not in ("analysis", "reasoning")):
                messages.append(dict(timestamp=record.get("timestamp"), **payload))
    exported_tools = [record for record in tool_records
                      if "call_id" in record["payload"]
                      and record["payload"]["call_id"] not in excluded_tool_calls]
    with (destination / "tool-history.jsonl").open("w", encoding="utf-8") as stream:
        for record in exported_tools:
            stream.write(json.dumps(record, ensure_ascii=False) + "\n")
    with (destination / "visible-chat.jsonl").open("w", encoding="utf-8") as stream:
        for message in messages:
            stream.write(json.dumps(message, ensure_ascii=False) + "\n")
    index = []
    for number, message in enumerate(messages, 1):
        if message["role"] == "user" or message.get("phase") in ("final", "final_answer"):
            text = "\n\n".join(part.get("text", "") for part in message.get("content", ())
                               if part.get("type") in ("input_text", "output_text", "text"))
            index.append(dict(jsonl_line=number, role=message["role"], phase=message.get("phase"),
                              timestamp=message.get("timestamp"), excerpt=text[:600]))
    (destination / "chat-turn-index.json").write_text(json.dumps(index, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    with (destination / "final-answers.md").open("w", encoding="utf-8") as stream:
        stream.write("# Historical final answers\n\nAvailable final answers in recorded order. "
                     "Older metrics describe their own experiments; use the handoff for current status.\n\n")
        for message in messages:
            if message.get("phase") in ("final", "final_answer"):
                stream.write(f"## {message.get('timestamp', '')}\n\n")
                stream.write("\n\n".join(p.get("text", "") for p in message.get("content", ())
                                           if p.get("type") in ("output_text", "text")) + "\n\n")
    image_count = 0
    with (destination / "visible-chat.md").open("w", encoding="utf-8") as stream:
        stream.write("# Available visible chat history\n\n"
                     "Exported user and assistant messages in recorded order. Tool outputs and "
                     "private reasoning are not part of this transcript. Structured attachment "
                     "references are retained in visible-chat.jsonl.\n\n")
        for message in messages:
            stream.write(f"## {message['role']} — {message.get('timestamp', '')}\n\n")
            for part in message.get("content", ()):
                if part.get("type") in ("input_text", "output_text", "text"):
                    stream.write(part.get("text", "") + "\n\n")
                elif part.get("type") in ("input_image", "image"):
                    image_url = part.get("image_url", "")
                    if isinstance(image_url, str) and image_url.startswith("data:image/png;base64,"):
                        image_count += 1
                        name = f"chat-image-{image_count:03d}.png"
                        (destination / name).write_bytes(base64.b64decode(image_url.split(",", 1)[1], validate=True))
                        stream.write(f"![Original chat screenshot]({name})\n\n")
                    else:
                        stream.write("[Image reference preserved in visible-chat.jsonl]\n\n")
    shutil.copyfile(args.original_prompt, destination / "original-project-brief.txt")
    inventory = []
    source_contents = {}
    for directory, folders, files in os.walk(root):
        folders.sort()
        for name in sorted(files):
            file = Path(directory) / name
            if file.is_symlink():
                continue
            stat = file.stat()
            entry = dict(path=file.relative_to(root).as_posix(), bytes=stat.st_size,
                         modified_ns=stat.st_mtime_ns)
            if entry["path"].split("/")[0] in ("drone_inspection", "tests", "gazebo", "docs") or name in ("README.md", ".gitignore"):
                if "__pycache__" not in file.parts:
                    contents = file.read_bytes()
                    source_contents[entry["path"]] = contents
                    entry["sha256"] = hashlib.sha256(contents).hexdigest()
            inventory.append(entry)
    (destination / "project-file-inventory.json").write_text(json.dumps(inventory, indent=2) + "\n", encoding="utf-8")
    with zipfile.ZipFile(destination / "source-and-chat.zip", "w", zipfile.ZIP_DEFLATED) as archive:
        for entry in inventory:
            if "sha256" in entry:
                archive.writestr("project/" + entry["path"], source_contents[entry["path"]])
        names = ["visible-chat.jsonl", "visible-chat.md", "tool-history.jsonl", "original-project-brief.txt", "project-file-inventory.json",
                 "chat-turn-index.json", "final-answers.md"] + [p.name for p in sorted(destination.glob("chat-image-*.png"))]
        for name in names:
            archive.write(destination / name, "handoff/" + name)
    summary = dict(exported_at_utc=datetime.now(timezone.utc).isoformat(),
                   source_chat_log=str(args.chat_log), source_bytes=args.chat_log.stat().st_size,
                   visible_messages=len(messages), roles=dict(Counter(m["role"] for m in messages)),
                   final_answers=sum(m.get("phase") in ("final", "final_answer") for m in messages),
                   extracted_png_screenshots=image_count,
                   public_tool_records=len(exported_tools),
                   excluded_app_metadata_records=len(tool_records) - len(exported_tools),
                   incomplete_source_lines=malformed, project_files=len(inventory),
                   indexed_bytes=sum(row["bytes"] for row in inventory),
                   scope="Available user/assistant messages, project tool calls/outputs, original brief, source snapshot, "
                         "and project file index. Flight captures stay in their original indexed folders. Private reasoning, "
                         "system/developer messages, and app/sidebar-history introspection records are excluded.")
    (destination / "archive-summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    with zipfile.ZipFile(destination / "source-and-chat.zip", "a", zipfile.ZIP_DEFLATED) as archive:
        archive.write(destination / "archive-summary.json", "handoff/archive-summary.json")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
