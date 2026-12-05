"""The slots the robot has filled, kept on disk (SPEC 7.1, 6.4).

``ZoneInventory`` (move_planner.py) says which capture slots hold a captured piece and which reserve slots are empty. Rebuilt only
from the move history it is wrong after a crash:

* a move whose chain was fully made but not yet committed is committed on restart without a chain in memory, so its slots were
  never counted and the next capture would be dropped on a piece already lying there;
* the capture zone emptied by the operator is counted full again;
* a history that cannot be replayed (PGN lost) says "nothing used" while the slots are full.

So the count is written to ``zones.json`` next to the game files, with the position it is valid for and, while a chain runs, the
slots that chain is going to fill (its **intent**), written BEFORE the first command of the chain is sent:

    {"capture_used": 3, "reserve_used": [0], "fen": "<position after the last applied move>",
     "in_flight": {"move": "e7e5", "capture_slots": [3], "reserve_slot": null}}      (``in_flight`` is null between chains)

``load`` reconciles the file with the game: a file one or more engine moves behind (a crash between the commit and the write) is
caught up from the history; a missing file is rebuilt from the history (and says so). An ``in_flight`` intent that is still there after
a restart tells the caller which slots a half-made chain may have filled.
"""

from __future__ import annotations

import json
import logging
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence

import chess

from desktop_app.core.game_state import GameState, PersistenceError, _atomic_write
from desktop_app.core.move_planner import MoveChain, ZoneInventory
from desktop_app.utils.settings import get_settings

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class ChainIntent:
    """The slots a chain that was started (and perhaps not finished) is going to fill."""

    move_uci: str
    capture_slots: tuple[int, ...]
    reserve_slot: Optional[int]

    @classmethod
    def of(cls, chain: MoveChain) -> "ChainIntent":
        return cls(chain.move_uci, tuple(chain.capture_slots_used), chain.reserve_slot_used)

    def as_json(self) -> dict[str, object]:
        return {"move": self.move_uci, "capture_slots": list(self.capture_slots), "reserve_slot": self.reserve_slot}


def apply_intent(inventory: ZoneInventory, intent: ChainIntent) -> ZoneInventory:
    """The inventory after the chain of ``intent`` has filled its slots."""
    return ZoneInventory(
        capture_used=inventory.capture_used + len(intent.capture_slots),
        reserve_used=inventory.reserve_used | ({intent.reserve_slot} if intent.reserve_slot is not None else set()),
    )


class ZoneLedger:
    """The on-disk copy of the ZoneInventory of one game folder."""

    def __init__(self, data_dir: Path, reserve_pieces: Sequence[chess.PieceType], capture_slot_count: int) -> None:
        self._path = Path(data_dir) / get_settings().paths.zones_file
        self._reserve_pieces = tuple(reserve_pieces)
        self._capture_slots = capture_slot_count
        self._inventory = ZoneInventory()
        self._fen: Optional[str] = None
        self._intent: Optional[ChainIntent] = None

    # ------------------------------------------------------------------ #

    @property
    def path(self) -> Path:
        return self._path

    @property
    def inventory(self) -> ZoneInventory:
        return self._inventory

    @property
    def intent(self) -> Optional[ChainIntent]:
        """The chain that was started and not settled: after a restart, its slots may hold a piece."""
        return self._intent

    def load(self, game: GameState) -> ZoneInventory:
        """The inventory that fits ``game`` (reconciled with its history), also kept as this ledger's state."""
        data = self._read()
        if data is None:
            self._inventory = ZoneInventory.from_history(game.history, self._reserve_pieces)
            self._intent = None
            logger.warning(
                "%s is missing: the used slots are rebuilt from the move history (%d capture slots, %d reserve slots); "
                "check the capture zone by eye", self._path.name, self._inventory.capture_used, len(self._inventory.reserve_used)
            )
        else:
            self._inventory, self._intent = data[0], data[2]
            self._catch_up(game, data[1])
        self._check_fits()
        self._fen = game.board.fen()
        self._write()
        return self._inventory

    def reset(self, fen: str) -> ZoneInventory:
        """A new game: every slot is empty (the operator cleared the zones before the first move)."""
        self._inventory = ZoneInventory()
        self._intent = None
        self._fen = fen
        self._write()
        return self._inventory

    def begin_chain(self, chain: MoveChain, fen: str) -> None:
        """Write the intent of ``chain`` BEFORE its first command is sent."""
        self._intent = ChainIntent.of(chain)
        self._fen = fen
        self._write()

    def commit(self, chain: Optional[MoveChain], fen_after: str) -> ZoneInventory:
        """The move was committed: its slots are filled now (``chain`` or, after a restart, the stored intent)."""
        if chain is not None:
            intent: Optional[ChainIntent] = ChainIntent.of(chain)
        else:
            intent = self._intent
        if intent is None:
            raise PersistenceError("a move is committed but neither its chain nor a stored intent says which slots it filled")
        self._inventory = apply_intent(self._inventory, intent)
        self._intent = None
        self._fen = fen_after
        self._check_fits()
        self._write()
        return self._inventory

    def cancel_chain(self) -> None:
        """The operator has put every piece of the unfinished chain back (the slots are empty again)."""
        self._intent = None
        self._write()

    def empty_capture_zone(self, fen: str) -> ZoneInventory:
        """The operator took every piece out of the capture zone."""
        self._inventory = ZoneInventory(capture_used=0, reserve_used=self._inventory.reserve_used)
        self._intent = None
        self._fen = fen
        self._write()
        return self._inventory

    # ------------------------------------------------------------------ #

    def _check_fits(self) -> None:
        if self._inventory.capture_used > self._capture_slots:
            raise PersistenceError(
                f"{self._path.name} says {self._inventory.capture_used} capture slots are used but the zone has {self._capture_slots}"
            )

    def _catch_up(self, game: GameState, stored_fen: Optional[str]) -> None:
        """The file may be behind the game by whole committed moves (a crash between the commit and the write)."""
        if stored_fen == game.board.fen():
            return
        history = game.history
        fens = [game.initial_fen] + [record.fen_after for record in history]
        if stored_fen in fens:
            behind = history[fens.index(stored_fen):]
            inventory = self._inventory.applying(behind, self._reserve_pieces)
            if behind:
                logger.warning("%s was %d move(s) behind the game: caught up from the history", self._path.name, len(behind))
            self._inventory = inventory
            if self._intent is not None and behind and any(r.uci == self._intent.move_uci for r in behind):
                self._intent = None  # that chain's move is committed and counted above
            return
        logger.warning(
            "%s is for a position that is not in this game's history (the history may have been lost): its counts are kept as they are",
            self._path.name,
        )

    def _read(self) -> Optional[tuple[ZoneInventory, Optional[str], Optional[ChainIntent]]]:
        if not self._path.exists():
            return None
        try:
            raw = json.loads(self._path.read_text(encoding="utf-8"))
            inventory = ZoneInventory(capture_used=int(raw["capture_used"]), reserve_used=frozenset(int(i) for i in raw["reserve_used"]))
            if inventory.capture_used < 0:
                raise ValueError("capture_used < 0")
            fen = raw.get("fen")
            flight = raw.get("in_flight")
            intent = (
                None
                if flight is None
                else ChainIntent(
                    str(flight["move"]),
                    tuple(int(i) for i in flight["capture_slots"]),
                    None if flight["reserve_slot"] is None else int(flight["reserve_slot"]),
                )
            )
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise PersistenceError(f"cannot read {self._path}: {exc}; check the capture zone and reserve by eye and delete the file") from exc
        return inventory, fen, intent

    def _write(self) -> None:
        payload = {
            "capture_used": self._inventory.capture_used,
            "reserve_used": sorted(self._inventory.reserve_used),
            "fen": self._fen,
            "in_flight": None if self._intent is None else self._intent.as_json(),
        }
        _atomic_write(self._path, json.dumps(payload, indent=2) + "\n")
