"""Scripted Anthropic Messages server for offline dsh tests. No network, no cost."""

import json
import threading
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


def tool_use(name, **arguments):
    return dict(type="tool_use", name=name, input=arguments)


def text(value):
    return dict(type="text", text=value)


def last_results(body):
    """Tool results (text and image flags) the model just received."""
    out = []
    for message in reversed(body["messages"]):
        if message["role"] != "user" or isinstance(message["content"], str):
            break
        blocks = [b for b in message["content"] if b.get("type") == "tool_result"]
        if not blocks:
            break
        loose = sum(b.get("type") == "image" for b in message["content"])
        for block in blocks:
            content = block.get("content")
            if isinstance(content, str):
                content = [dict(type="text", text=content)]
            out.append(
                dict(
                    text="".join(c.get("text", "") for c in content or [] if c["type"] == "text"),
                    images=sum(c["type"] == "image" for c in content or []) + loose,
                    error=block.get("is_error", False),
                )
            )
        break
    return list(reversed(out))


@contextmanager
def fake_model(script):
    """script(body, n) -> list of content blocks for request n (1-based)."""
    bodies = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            bodies.append(body)
            blocks = script(body, len(bodies))
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.end_headers()

            def emit(kind, **data):
                try:
                    self.wfile.write(
                        f"event: {kind}\ndata: {json.dumps(dict(type=kind, **data))}\n\n".encode()
                    )
                except OSError:
                    pass

            emit(
                "message_start",
                message=dict(
                    id=f"msg_{len(bodies)}",
                    type="message",
                    role="assistant",
                    content=[],
                    model=body["model"],
                    stop_reason=None,
                    stop_sequence=None,
                    usage=dict(input_tokens=10, output_tokens=0),
                ),
            )
            uses = False
            for i, block in enumerate(blocks):
                if block["type"] == "text":
                    emit("content_block_start", index=i, content_block=dict(type="text", text=""))
                    emit("content_block_delta", index=i, delta=dict(type="text_delta", text=block["text"]))
                else:
                    uses = True
                    emit(
                        "content_block_start",
                        index=i,
                        content_block=dict(type="tool_use", id=f"call_{len(bodies)}_{i}", name=block["name"], input={}),
                    )
                    emit(
                        "content_block_delta",
                        index=i,
                        delta=dict(type="input_json_delta", partial_json=json.dumps(block["input"])),
                    )
                emit("content_block_stop", index=i)
            emit(
                "message_delta",
                delta=dict(stop_reason="tool_use" if uses else "end_turn", stop_sequence=None),
                usage=dict(output_tokens=5),
            )
            emit("message_stop")

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        thread = threading.Thread(target=server.serve_forever, args=(0.1,), daemon=True)
        thread.start()
        try:
            yield f"http://127.0.0.1:{server.server_port}/v1/messages", bodies
        finally:
            server.shutdown()
