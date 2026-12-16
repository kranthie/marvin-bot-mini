"""Serve the shared BOM checklist locally or print its public catalog with --catalog."""

import argparse
import csv
import json
import os
import tempfile
import threading
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from book import BOOK, GROUPS, line_value, read_book

PAGE = BOOK.with_name("checklist.html")
STATE = BOOK.with_name("checklist.local.json")
FORMAT = "marvin-bot-mini.bom-checklist.v1"
LOCK = threading.Lock()
EMPTY = {"ordered": False, "inHand": False, "note": ""}


def catalog():
    data = read_book()
    bought = [
        dict(
            key="buy/" + r["id"],
            group=GROUPS[r["group"]],
            name=r["item"],
            qty=r["qty"],
            spares=r["spares"],
            lineUsd=line_value(r),
            detail=r.get("notes") or "",
        )
        for r in data["lines"]
    ]
    # Keep purchases shared and print progress specific to this revision.
    changes = BOOK.parents[1] / "description" / "print_changes.csv"
    with changes.open(encoding="utf-8", newline="") as stream:
        revised = {row["part"]: row for row in csv.DictReader(stream)}
    # Keep hidden parts' progress available when opening an older design.
    omitted = {name for name, row in revised.items() if row.get("reframe_qty") == "0"}
    data["parts"] = [part for part in data["parts"] if part["part"] not in omitted]
    for part in data["parts"]:
        if row := revised.get(part["part"]):
            part.update(
                material=row["reframe_material"],
                size_mm=row["reframe_mm"],
                notes=row["reframe_notes"],
            )
    made = [
        dict(
            key="make/" + r["part"] + "/reframe",
            group=r["material"],
            name=r["part"].replace("_", " ").capitalize(),
            qty=r["qty"],
            spares=0,
            detail=" · ".join(
                filter(
                    None,
                    [
                        r["size_mm"] + " mm" if r.get("size_mm") else "",
                        r.get("notes"),
                    ],
                )
            ),
        )
        for r in data["parts"]
    ]
    return bought + made


def validate_items(items, *, partial):
    if not isinstance(items, dict):
        raise ValueError("Expected an item dictionary.")
    for key, fields in items.items():
        if not key.startswith(("buy/", "make/")) or not isinstance(fields, dict):
            raise ValueError("Invalid checklist item.")
        if fields.keys() - EMPTY.keys() or (not partial and fields.keys() != EMPTY.keys()):
            raise ValueError("Invalid checklist fields.")
        if any(type(v) is not type(EMPTY[k]) for k, v in fields.items()):
            raise ValueError("Invalid checklist value.")
    return items


def read_state():
    try:
        doc = json.loads(STATE.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}
    if not isinstance(doc, dict) or doc.get("format") != FORMAT:
        raise ValueError("Unrecognized progress file.")
    return validate_items(doc.get("items"), partial=False)


def save(changes):
    # Merge only the edited fields, including when multiple tabs share the server.
    with LOCK:
        items = read_state()
        for key, fields in changes.items():
            items[key] = {**EMPTY, **items.get(key, {}), **fields}
        payload = json.dumps({"format": FORMAT, "items": items}, indent=2, ensure_ascii=False)
        with tempfile.NamedTemporaryFile(
            dir=STATE.parent, prefix=STATE.name + ".", delete=False
        ) as out:
            tmp = Path(out.name)
            try:
                out.write((payload + "\n").encode())
                out.close()
                os.replace(tmp, STATE)
            finally:
                tmp.unlink(missing_ok=True)


class Handler(BaseHTTPRequestHandler):
    def respond(self, data, media="application/json"):
        body = data if isinstance(data, bytes) else json.dumps(data).encode()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", media)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def local_request(self):
        host = f"127.0.0.1:{self.server.server_port}"
        return (
            self.headers.get("Host") == host
            and self.headers.get("Origin", f"http://{host}") == f"http://{host}"
        )

    def do_GET(self):
        if not self.local_request():
            return self.send_error(HTTPStatus.FORBIDDEN)
        try:
            if self.path == "/":
                return self.respond(PAGE.read_bytes(), "text/html; charset=utf-8")
            if self.path == "/api/checklist":
                return self.respond({"catalog": catalog(), "items": read_state()})
        except (OSError, ValueError):
            return self.send_error(
                HTTPStatus.INTERNAL_SERVER_ERROR, "Could not read checklist files"
            )
        self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self):
        if not self.local_request() or self.headers.get_content_type() != "application/json":
            return self.send_error(HTTPStatus.FORBIDDEN)
        if self.path != "/api/progress":
            return self.send_error(HTTPStatus.NOT_FOUND)
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 4 * 1024 * 1024:
                return self.send_error(HTTPStatus.REQUEST_ENTITY_TOO_LARGE)
            changes = validate_items(json.loads(self.rfile.read(size)), partial=True)
        except (ValueError, TypeError):
            return self.send_error(HTTPStatus.BAD_REQUEST, "Invalid progress data")
        try:
            save(changes)
        except (OSError, ValueError):
            return self.send_error(HTTPStatus.INTERNAL_SERVER_ERROR, "Could not save progress")
        self.respond({"saved": True})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--catalog", action="store_true", help="Print the parts without progress")
    if parser.parse_args().catalog:
        # GitHub Pages builds must never load the checkout's private progress file.
        print(json.dumps(catalog()))
        raise SystemExit
    with ThreadingHTTPServer(("127.0.0.1", 8765), Handler) as server:
        print("Open http://127.0.0.1:8765/ in your browser. Press Ctrl+C to stop.", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
