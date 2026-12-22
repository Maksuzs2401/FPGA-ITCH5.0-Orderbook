#!/usr/bin/env python3
"""
NASDAQ TotalView-ITCH 5.0 Slicer & Golden Reference Order Book
Outputs:
  1. filtered_stimulus.itch  (2-byte BE length + raw ITCH 5.0 payload bytes)
  2. golden_bbo.csv          (cycle-accurate scoreboard for RTL verification)
"""
import argparse
import csv
import gzip
import struct
from collections import defaultdict


class GoldenOrderBook:
    def __init__(self):
        # order_ref -> [side ('B'/'S'), price (int), shares (int)]
        self.orders = {}
        self.bids = defaultdict(int)  # price -> aggregate shares
        self.asks = defaultdict(int)  # price -> aggregate shares

    def _add_level(self, side: str, price: int, delta: int):
        book = self.bids if side == "B" else self.asks
        book[price] += delta
        if book[price] <= 0:
            book.pop(price, None)

    def apply(self, msg: bytes):
        mtype = chr(msg[0])

        if mtype in ("A", "F"):
            order_ref = struct.unpack(">Q", msg[11:19])[0]
            side = chr(msg[19])
            shares = struct.unpack(">I", msg[20:24])[0]
            price = struct.unpack(">I", msg[32:36])[0]
            self.orders[order_ref] = [side, price, shares]
            self._add_level(side, price, shares)
            return mtype, order_ref

        elif mtype in ("E", "C", "X"):
            order_ref, qty = struct.unpack(">QI", msg[11:23])
            if order_ref in self.orders:
                side, price, rem = self.orders[order_ref]
                removed = min(rem, qty)
                self._add_level(side, price, -removed)
                if rem - removed <= 0:
                    del self.orders[order_ref]
                else:
                    self.orders[order_ref][2] = rem - removed
            return mtype, order_ref

        elif mtype == "D":
            order_ref = struct.unpack(">Q", msg[11:19])[0]
            if order_ref in self.orders:
                side, price, rem = self.orders.pop(order_ref)
                self._add_level(side, price, -rem)
            return mtype, order_ref

        elif mtype == "U":
            old_ref, new_ref, new_shares, new_price = struct.unpack(">QQII", msg[11:35])
            if old_ref in self.orders:
                side, old_price, old_rem = self.orders.pop(old_ref)
                self._add_level(side, old_price, -old_rem)
                self.orders[new_ref] = [side, new_price, new_shares]
                self._add_level(side, new_price, new_shares)
            return mtype, new_ref

        return None, 0

    def bbo(self):
        best_bid = max(self.bids.keys()) if self.bids else 0
        bid_qty = self.bids[best_bid] if best_bid else 0
        best_ask = min(self.asks.keys()) if self.asks else 0
        ask_qty = self.asks[best_ask] if best_ask else 0
        return best_bid, bid_qty, best_ask, ask_qty


def pack_frame(payload: bytes) -> bytes:
    return struct.pack(">H", len(payload)) + payload


def generate_demo_itch(path: str, symbol: str = "AAPL", locate: int = 13):
    """Generates a byte-accurate ITCH 5.0 fixture including RAW pipeline hazard sequences."""
    sym8 = symbol.ljust(8).encode("ascii")
    ts = (34_200_000_000_000).to_bytes(6, "big")  # 09:30:00.000000000
    frames = []

    r_msg = b"R" + struct.pack(">HH", locate, 1) + ts + sym8 + b"Q N" + struct.pack(">I", 100) + b"N" * 11
    assert len(r_msg) == 39
    frames.append(pack_frame(r_msg))

    events = [
        (b"A" + struct.pack(">HH", locate, 0) + ts + struct.pack(">QcI", 1001, b"B", 500) + sym8 + struct.pack(">I", 1_500_000)),
        (b"A" + struct.pack(">HH", locate, 0) + ts + struct.pack(">QcI", 1002, b"B", 300) + sym8 + struct.pack(">I", 1_500_100)),
        (b"A" + struct.pack(">HH", locate, 0) + ts + struct.pack(">QcI", 2001, b"S", 400) + sym8 + struct.pack(">I", 1_500_500)),
        (b"A" + struct.pack(">HH", locate, 0) + ts + struct.pack(">QcI", 2002, b"S", 250) + sym8 + struct.pack(">I", 1_500_400)),
        (b"A" + struct.pack(">HH", locate, 0) + ts + struct.pack(">QcI", 1003, b"B", 600) + sym8 + struct.pack(">I", 1_500_200)),
        (b"X" + struct.pack(">HH", locate, 0) + ts + struct.pack(">QI", 1003, 200)),
        (b"E" + struct.pack(">HH", locate, 0) + ts + struct.pack(">QIQ", 2002, 200, 99901)),
        (b"U" + struct.pack(">HH", locate, 0) + ts + struct.pack(">QQII", 1003, 1004, 800, 1_500_300)),
        (b"D" + struct.pack(">HH", locate, 0) + ts + struct.pack(">Q", 2002)),
    ]
    for ev in events:
        frames.append(pack_frame(ev))

    with open(path, "wb") as f:
        f.writelines(frames)
    print(f"[+] Wrote {len(frames)} binary ITCH 5.0 frames to {path}")


def process_stream(in_path: str, symbol: str, max_msgs: int, out_bin: str, out_csv: str):
    opener = gzip.open if in_path.endswith(".gz") else open
    book = GoldenOrderBook()
    target_locate = None
    kept = 0

    with opener(in_path, "rb") as fin, open(out_bin, "wb") as fout, open(out_csv, "w", newline="") as fcsv:
        writer = csv.writer(fcsv)
        writer.writerow(["seq", "type", "order_ref", "bid_px", "bid_qty", "ask_px", "ask_qty"])

        while kept < max_msgs:
            hdr = fin.read(2)
            if len(hdr) < 2:
                break
            mlen = struct.unpack(">H", hdr)[0]
            msg = fin.read(mlen)
            if len(msg) < mlen:
                break

            mtype = chr(msg[0])
            locate = struct.unpack(">H", msg[1:3])[0]

            if mtype == "R":
                sym = msg[11:19].decode("ascii", errors="ignore").strip()
                if sym == symbol:
                    target_locate = locate
                    fout.write(hdr + msg)
                    print(f"[+] Matched {symbol} -> Stock Locate {target_locate}")
                continue

            if target_locate is not None and locate == target_locate and mtype in ("A", "F", "E", "C", "X", "D", "U"):
                fout.write(hdr + msg)
                applied_type, ref = book.apply(msg)
                if applied_type:
                    kept += 1
                    b_px, b_qty, a_px, a_qty = book.bbo()
                    writer.writerow([kept, applied_type, ref, b_px, b_qty, a_px, a_qty])

    print(f"[+] Done: exported {kept} filtered '{symbol}' book updates -> {out_bin} & {out_csv}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--generate-demo", action="store_true", help="Create local binary ITCH 5.0 test fixture")
    ap.add_argument("--input", default="data/demo.itch", help="Input .itch or .gz file")
    ap.add_argument("--symbol", default="AAPL", help="Target ticker symbol")
    ap.add_argument("--max-msgs", type=int, default=100_000)
    args = ap.parse_args()

    if args.generate_demo:
        generate_demo_itch(args.input, symbol=args.symbol)
    process_stream(args.input, args.symbol, args.max_msgs, "data/filtered_stimulus.itch", "data/golden_bbo.csv")
