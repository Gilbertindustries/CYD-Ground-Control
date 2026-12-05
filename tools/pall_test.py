#!/usr/bin/env python3
"""Regression test for the parameter browser (src/main.cpp: pallGroupOf,
pallCatsRebuildL, pallMatchL, pallRows, drawPall's scroll window, pallActivate).

The page is a two-level browser: a scrollable list of groups with per-group
counts, drilled into one group's parameters, with a search that flattens the
whole table. Those are five interacting pieces of logic that are easy to break
silently (a wrong count, a search that only looks inside the current group, a
selection that scrolls off screen, a group row that opens the wrong group), so
each one is transliterated here and tested directly.
"""
import sys

PALL_CATS = 40          # must match main.cpp
PALL_VIS = 8            # rows on screen


# ---- transliterations -------------------------------------------------------
def group_of(pid):
    """prefix before the first '_', max 8 chars (pallGroupOf)"""
    out = []
    for ch in pid:
        if ch == "_" or len(out) >= 8:
            break
        out.append(ch)
    return "".join(out)


def rebuild(store):
    """pallCatsRebuildL: sorted, unique groups + per-group counts"""
    tab, cnt = [], []
    for pid in store:
        g = group_of(pid)
        if not g:
            continue
        if g in tab:                       # sorted-unique insert keeps order
            cnt[tab.index(g)] += 1
            continue
        if len(tab) >= PALL_CATS:
            continue
        at = 0
        while at < len(tab) and tab[at] < g:
            at += 1
        tab.insert(at, g)
        cnt.insert(at, 1)
    return tab, cnt


def match(pid, group, tab, filt):
    """pallMatchL: a search is GLOBAL, otherwise the browsed group applies"""
    if not filt:
        return group < 0 or group >= len(tab) or group_of(pid) == tab[group]
    return filt.lower() in pid.lower()


def count(store, group, tab, filt):
    return sum(1 for p in store if match(p, group, tab, filt))


def show_params(filt, mode):
    return bool(filt) or mode == 1


def rows(store, group, tab, filt, mode):
    """pallRows: selectable rows below the search row"""
    if not show_params(filt, mode):
        return len(tab) + 1                # "ALL" + one row per group
    return count(store, group, tab, filt)


def window(sel, scroll, n_rows, vis=PALL_VIS):
    """drawPall's scroll-window clamp (sel is 0-based)"""
    if n_rows <= 0:
        return 0, 0
    if sel < 0:
        sel = 0
    if sel >= n_rows:
        sel = n_rows - 1
    if sel < scroll:
        scroll = sel
    if sel > scroll + vis - 1:
        scroll = sel - vis + 1
    if scroll < 0:
        scroll = 0
    if n_rows <= vis:
        scroll = 0
    return sel, scroll


PALL_RH = 18            # row height in px (must match main.cpp)


def scrollbar(n_rows, scroll, vis=PALL_VIS, rh=PALL_RH):
    """thumb geometry in PIXELS: (visible?, thumb_h, thumb_y_offset)"""
    if n_rows <= vis:
        return False, 0, 0
    h = vis * rh
    th = (h * vis) // n_rows
    if th < 12:
        th = 12
    ty = (h - th) * scroll // (n_rows - vis)
    return True, th, ty


def drill_in(row, tab):
    """pallActivate in group mode -> (group, mode, sel)"""
    if row < 0 or row > len(tab):
        return None
    return ((row - 1) if row > 0 else -1), 1, 1


def make_table():
    spec = [("ATC_RAT_RLL_P", 250), ("ATC_RAT_PIT_P", 250), ("BATT_CAPACITY", 3),
            ("SERVO1_FUNCTION", 4), ("SERVO2_FUNCTION", 4), ("EK3_ENABLE", 1),
            ("WPNAV_SPEED", 5), ("RTL_ALT", 2), ("INS_ACCEL_FILTER", 19),
            ("ARHS_CRUISE_SPEED", 8), ("FORMAT_VERSION", 1), ("LOIT_SPEED", 6)]
    out = []
    for name, n in spec:
        for k in range(n):
            out.append(name if k == 0 else "%s%d" % (name, k))
    return out


def main():
    fails = 0

    def chk(name, cond, detail=""):
        nonlocal fails
        print(("PASS " if cond else "FAIL ") + name + ("  " + detail if detail else ""))
        fails += 0 if cond else 1

    # 1. group labels
    chk("group is the prefix before '_'",
        [group_of(x) for x in ("ATC_RAT_PIT_P", "BATT_CAPACITY", "SERVO1_FUNCTION",
                               "FORMAT_VERSION", "SHORT")]
        == ["ATC", "BATT", "SERVO1", "FORMAT", "SHORT"])
    chk("group label is capped at 8 chars",
        group_of("ABCDEFGHIJK_TAIL") == "ABCDEFGH")

    store = make_table()
    tab, cnt = rebuild(store)
    total = len(store)

    # 2. the group table is sorted, unique, and its counts add up
    chk("group table is sorted", tab == sorted(tab), str(tab))
    chk("group table has no duplicates", len(tab) == len(set(tab)))
    chk("group counts sum to the store size", sum(cnt) == total,
        "%d vs %d" % (sum(cnt), total))
    chk("each group count matches a direct count",
        all(cnt[i] == sum(1 for p in store if group_of(p) == tab[i])
            for i in range(len(tab))))

    # 3. the group list is "ALL" + every group
    chk("group list has ALL + every group",
        rows(store, -1, tab, "", 0) == len(tab) + 1,
        "%d rows" % rows(store, -1, tab, "", 0))

    # 4. browsing a group shows only that group
    gi = tab.index("SERVO1")
    chk("browsing SERVO1 shows only SERVO1 parameters",
        count(store, gi, tab, "") == cnt[gi], "%d" % count(store, gi, tab, ""))
    chk("SERVO1 count is right", cnt[gi] == 4, str(cnt[gi]))

    # 5. a search is GLOBAL - the whole point of having a search at all
    n_all = count(store, -1, tab, "RAT")
    n_atc = count(store, tab.index("ATC"), tab, "RAT")
    n_bat = count(store, tab.index("BATT"), tab, "RAT")
    chk("search ignores the browsed group", n_all == n_atc == n_bat,
        "all=%d atc=%d batt=%d" % (n_all, n_atc, n_bat))
    chk("search finds the expected parameters", n_all == 500, "%d" % n_all)
    chk("search is case-insensitive",
        count(store, -1, tab, "rat") == count(store, -1, tab, "RAT"))
    chk("a search forces the parameter list, not the group list",
        show_params("RAT", 0) and not show_params("", 0))
    chk("rows in search mode == number of matches",
        rows(store, -1, tab, "BATT", 0) == 3)

    # 6. the scroll window always keeps the selection visible
    bad = []
    for n_rows in (1, 7, 8, 9, 41, 1002):
        for sel in range(-2, n_rows + 3):
            s, sc = window(sel, 0, n_rows)
            if not (0 <= s < n_rows):
                bad.append((n_rows, sel, s, sc))
            elif not (sc <= s < sc + PALL_VIS):
                bad.append((n_rows, sel, s, sc))
            elif sc < 0 or (n_rows > PALL_VIS and sc > n_rows - PALL_VIS):
                bad.append((n_rows, sel, s, sc))
    chk("selection is always inside the visible window", not bad, str(bad[:3]))

    # 7. scrollbar geometry never divides by zero and stays inside its track
    bad = []
    for n_rows in (9, 20, 41, 1002):          # 8 rows needs no scrollbar
        h = PALL_VIS * PALL_RH
        for sc in range(0, n_rows - PALL_VIS + 1):
            vis, th, ty = scrollbar(n_rows, sc)
            if not vis or th < 12 or ty < 0 or ty + th > h:
                bad.append((n_rows, sc, th, ty))
    chk("scrollbar thumb stays inside its track", not bad, str(bad[:3]))
    chk("no scrollbar when everything fits", not scrollbar(PALL_VIS, 0)[0])

    # 8. clicking a group row opens THAT group; row 0 is ALL
    chk("row 0 opens ALL", drill_in(0, tab) == (-1, 1, 1), str(drill_in(0, tab)))
    chk("row 1 opens the first group", drill_in(1, tab) == (0, 1, 1))
    chk("row N opens group N-1", drill_in(len(tab), tab) == (len(tab) - 1, 1, 1))
    chk("out-of-range rows are ignored", drill_in(len(tab) + 1, tab) is None)

    # 9. every parameter lands in exactly one group
    chk("ALL equals the sum of every individual group",
        count(store, -1, tab, "") == sum(count(store, i, tab, "")
                                        for i in range(len(tab))))
    chk("no group is empty", all(c > 0 for c in cnt))

    print()
    print("ALL PASS - the parameter browser groups, searches and scrolls "
          "correctly" if fails == 0 else "%d FAILURE(S)" % fails)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())