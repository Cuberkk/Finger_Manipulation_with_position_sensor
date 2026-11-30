"""Generate the agreed 10-participant allocation table using only the standard library.

Run: python docs/user_study_docs/latin_square_design/utils/generate_latin_square_design.py
Output: docs/user_study_docs/latin_square_design/latin_square_allocation.csv (replaced on each run).

A = Roll, B = Pitch, C = Yaw, D = Finger gaiting.
S1 = ABDC, S2 = BCAD, S3 = CDBA, S4 = DACB.
For each size, complete the four practice tasks once (20 cycles each), then
10 measured rounds of four trials (5 cycles per trial). Both sizes use the
same measured round schedule. Allocation IDs are slots, not participant IDs:
assign the ten complete rows to participants randomly without replacement.

The fixed seed reproduces the table discussed in chat. A balanced Latin square
alone does not generate that table: the search also balances round boundaries.
This design is specific to 10 participants, 4 tasks, 10 rounds, and 2 sizes.
Training order is approximately balanced within size, but its combination with
size presentation order and the training-to-measurement boundary is not balanced.
This allocation summary is not a GUI Trials_lookup.csv file.
"""

from collections import Counter
import csv
import math
from pathlib import Path
import random


SEED = 20261125
ORDERS = tuple(
    "".join("ABCD"[(task + row) % 4] for task in (0, 1, 3, 2))
    for row in range(4)
)
PAIRS = tuple((a, b) for a in "ABCD" for b in "ABCD" if a != b)


def balance_score(schedules):
    """Penalize round-position imbalance and uneven transitions between rounds."""
    position_cost = sum(
        (sum(row[round_index] == order for row in schedules) - 2.5) ** 2
        for round_index in range(10)
        for order in range(4)
    )
    boundaries = Counter(
        (ORDERS[a][-1], ORDERS[b][0])
        for row in schedules
        for a, b in zip(row, row[1:])
    )
    transition_cost = sum((boundaries[pair] - 7.5) ** 2 for pair in PAIRS)
    repeats = sum(boundaries[task, task] for task in "ABCD")
    return 5 * position_cost + transition_cost + 30 * repeats


def generate_round_orders():
    """Use seeded simulated annealing to reproduce the agreed round schedules."""
    rng = random.Random(SEED)
    # Two complete squares per participant plus 20 extras give 25 uses per order.
    extras = [(0, 1), (1, 0), (2, 3), (3, 2)] * 2 + [(0, 2), (1, 3)]
    schedules = [
        [(participant + r) % 4 for r in range(8)] + list(extras[participant])
        for participant in range(10)
    ]
    for row in schedules:
        rng.shuffle(row)
    current = balance_score(schedules)
    for step in range(150_000):
        row = schedules[rng.randrange(10)]
        a, b = rng.sample(range(10), 2)
        if row[a] == row[b]:
            continue
        row[a], row[b] = row[b], row[a]
        candidate = balance_score(schedules)
        temperature = max(0.25, 6 * (1 - (step % 30_000) / 30_000))
        if candidate <= current or rng.random() < math.exp(
            (current - candidate) / temperature):
            current = candidate
            # Integer minima: 40 position terms * .25 * 5 + 12 pair terms * .25.
            if current == 53:
                return schedules
        else:
            row[a], row[b] = row[b], row[a]
    raise RuntimeError("Search did not reach the required balance; no CSV was written.")


def validate_design(schedules, allocations):
    """Assert the trial counts and balance claims, including round boundaries."""
    assert len(schedules) == len(allocations) == 10
    assert Counter(order for row in schedules for order in row) == dict.fromkeys(range(4), 25)
    transitions = Counter()
    for row in schedules:
        assert len(row) == 10 and set(row) == set(range(4))
        assert sorted(Counter(row).values()) == [2, 2, 3, 3]
        trials = "".join(ORDERS[order] for order in row)
        assert len(trials) == 40 and Counter(trials) == dict.fromkeys("ABCD", 10)
        assert all(a != b for a, b in zip(trials, trials[1:]))
        transitions.update(zip(trials, trials[1:]))
    assert set(transitions) == set(PAIRS)
    assert sorted(transitions.values()) == [32] * 6 + [33] * 6
    for round_index in range(10):
        assert sorted(Counter(row[round_index] for row in schedules).values()) == [2, 2, 3, 3]
    for position in range(4):
        assert Counter(ORDERS[order][position] for row in schedules for order in row) == dict.fromkeys("ABCD", 25)
    assert len({row["allocation_id"] for row in allocations}) == 10
    assert Counter(row["object_size_order_mm"] for row in allocations) == {"50 80": 5, "80 50": 5}
    practice_totals = Counter()
    for size in (50, 80):
        counts = Counter(row[f"practice_{size}_mm"] for row in allocations)
        assert counts == dict(zip(("S1", "S2", "S3", "S4"), (3, 3, 2, 2) if size == 50 else (2, 2, 3, 3)))
        practice_totals.update(counts)
    assert practice_totals == dict.fromkeys(("S1", "S2", "S3", "S4"), 5)


def generate_design():
    """Return ten checked allocation rows without writing files."""
    schedules = generate_round_orders()
    allocations = [
        {
            "allocation_id": f"{i + 1:02d}",
            "object_size_order_mm": "50 80" if i % 2 == 0 else "80 50",
            "practice_50_mm": f"S{i % 4 + 1}",
            "practice_80_mm": f"S{(i + 2) % 4 + 1}",
            "measured_round_orders_each_size": " ".join(str(order + 1) for order in row),
        }
        for i, row in enumerate(schedules)
    ]
    validate_design(schedules, allocations)
    return allocations


def main():
    allocations = generate_design()
    output = Path(__file__).resolve().parent.parent / "latin_square_allocation.csv"
    with output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(allocations[0]))
        writer.writeheader()
        writer.writerows(allocations)
    print(f"Validated and saved 10 allocations to {output}")
    print(f"Seed: {SEED}; A=Roll, B=Pitch, C=Yaw, D=Finger gaiting")
    for i, order in enumerate(ORDERS, 1):
        print(f"S{i}: {' -> '.join(order)}")
    print("Per size: four practice tasks x 20 cycles; 40 measured trials x 5 cycles.")


if __name__ == "__main__":
    main()
