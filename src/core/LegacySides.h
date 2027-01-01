// Included inside the map readers' anonymous namespaces. Historical CSV and
// binary L means negative lateral. Convert exactly once at each I/O boundary.
ProfileParams LegacySides(ProfileParams p) {
    std::swap(p.halfWidthL, p.halfWidthR);
    std::swap(p.runoffInnerL, p.runoffInnerR);
    std::swap(p.runoffOuterL, p.runoffOuterR);
    std::swap(p.runoffDropInL, p.runoffDropInR);
    std::swap(p.runoffDropOutL, p.runoffDropOutR);
    return p;
}

ZoneKind LegacySides(ZoneKind k) {
    if (k == ZoneKind::RunoffLeft) return ZoneKind::RunoffRight;
    if (k == ZoneKind::RunoffRight) return ZoneKind::RunoffLeft;
    return k;
}

WallSide LegacySides(WallSide s) {
    if (s == WallSide::Left) return WallSide::Right;
    if (s == WallSide::Right) return WallSide::Left;
    return s;
}
