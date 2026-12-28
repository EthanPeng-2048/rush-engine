module;
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <expected>
#include <exstl/errors.hpp>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

module rush.engine.audio;

// assets/audio/*.csv 的读取。字段表见 docs/audio.md §4。
// 解析规则（三份文件共用）：'#' 开头是注释；空行忽略；第一行是表头；其余按逗号
// 切列、两侧空白忽略。数字走 strtof + endptr 检查——T20 记过的教训是 endptr 不查
// 会让 bad value 静静变成 0。
namespace apex {
namespace {

std::string Trim(const std::string& s) {
    std::size_t begin = 0;
    std::size_t end = s.size();
    while (begin < end && std::isspace(static_cast<unsigned char>(s[begin]))) ++begin;
    while (end > begin && std::isspace(static_cast<unsigned char>(s[end - 1]))) --end;
    return s.substr(begin, end - begin);
}

bool StartsWithHash(const std::string& s) {
    const std::string t = Trim(s);
    return t.empty() || t[0] == '#';
}

std::vector<std::string> SplitCsv(const std::string& line) {
    std::vector<std::string> cells;
    std::string cell;
    for (const char c : line) {
        if (c == ',') {
            cells.push_back(Trim(cell));
            cell.clear();
        } else {
            cell.push_back(c);
        }
    }
    cells.push_back(Trim(cell));
    return cells;
}

bool ParseFloat(const std::string& text, float& out) {
    if (text.empty()) return false;
    char* end = nullptr;
    const float value = std::strtof(text.c_str(), &end);
    if (end == text.c_str() || *end != '\0') return false;
    if (!std::isfinite(value)) return false;
    out = value;
    return true;
}

bool ReadLines(const std::string& path, std::vector<std::string>& out, std::string& why) {
    std::ifstream in(path);
    if (!in) {
        why = "cannot open audio data file '" + path + "'";
        return false;
    }
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        out.push_back(line);
    }
    if (out.empty()) {
        why = "audio data file '" + path + "' is empty";
        return false;
    }
    return true;
}

bool IsNumberRow(const std::vector<std::string>& cells) {
    float probe = 0.f;
    return !cells.empty() && ParseFloat(cells[0], probe);
}

}  // namespace

bool AudioTables::Find(const char* key, float& out) const {
    if (key == nullptr) return false;
    for (const auto& entry : scalars_) {
        if (entry.first == key) {
            out = entry.second;
            return true;
        }
    }
    return false;
}

float AudioTables::GetOr(const char* key, float fallback) const {
    float value = fallback;
    Find(key, value);
    return value;
}

float AudioTables::LevelDb(float rpm) const {
    if (level_.empty()) return 0.f;
    if (rpm <= level_.front().rpm) return level_.front().gainDb;
    if (rpm >= level_.back().rpm) return level_.back().gainDb;
    for (std::size_t i = 1; i < level_.size(); ++i) {
        if (rpm > level_[i].rpm) continue;
        const LevelPoint& a = level_[i - 1];
        const LevelPoint& b = level_[i];
        const float span = b.rpm - a.rpm;
        if (span <= 0.f) return b.gainDb;
        const float t = (rpm - a.rpm) / span;
        return a.gainDb + (b.gainDb - a.gainDb) * t;
    }
    return level_.back().gainDb;
}

const EventRow* AudioTables::FindEvent(const char* kind) const {
    if (kind == nullptr) return nullptr;
    for (const EventRow& row : events_) {
        if (row.kind == kind) return &row;
    }
    return nullptr;
}

rush::Result<AudioTables> AudioTables::Load(const std::string& scalarCsv,
                                            const std::string& harmonicsCsv,
                                            const std::string& eventsCsv,
                                            const std::string& levelCsv) {
    AudioTables table;
    std::string why;
    std::vector<std::string> lines;

    // --- 标量键 ---------------------------------------------------------------
    lines.clear();
    if (!ReadLines(scalarCsv, lines, why)) return std::unexpected(rush::Error{why});
    for (const std::string& line : lines) {
        if (StartsWithHash(line)) continue;
        const std::vector<std::string> cells = SplitCsv(line);
        if (!cells.empty() && cells[0] == "key") continue;  // 表头 key,value,unit,note
        if (cells.size() < 2) {
            return std::unexpected(rush::Error{scalarCsv + ": row needs key,value: '" + line + "'"});
        }
        float value = 0.f;
        if (!ParseFloat(cells[1], value)) {
            return std::unexpected(
                rush::Error{scalarCsv + ": bad number for key '" + cells[0] + "': '" + cells[1] + "'"});
        }
        table.scalars_.emplace_back(cells[0], value);
    }
    if (table.scalars_.empty()) {
        return std::unexpected(rush::Error{scalarCsv + ": no scalar rows"});
    }

    // --- 发动机谐波表 ---------------------------------------------------------
    lines.clear();
    if (!ReadLines(harmonicsCsv, lines, why)) return std::unexpected(rush::Error{why});
    for (const std::string& line : lines) {
        if (StartsWithHash(line)) continue;
        const std::vector<std::string> cells = SplitCsv(line);
        if (!IsNumberRow(cells)) continue;  // header
        if (cells.size() < 5) {
            return std::unexpected(
                rush::Error{harmonicsCsv + ": row needs order,amplitude,phase,load_slope,roughness: '" +
                            line + "'"});
        }
        EngineHarmonicRow row;
        if (!ParseFloat(cells[0], row.order) || !ParseFloat(cells[1], row.amplitude) ||
            !ParseFloat(cells[2], row.phaseDeg) || !ParseFloat(cells[3], row.loadSlope) ||
            !ParseFloat(cells[4], row.roughness)) {
            return std::unexpected(rush::Error{harmonicsCsv + ": bad number in row '" + line + "'"});
        }
        if (row.order <= 0.f) {
            return std::unexpected(rush::Error{harmonicsCsv + ": order must be > 0 in row '" + line + "'"});
        }
        table.harmonics_.push_back(row);
    }
    if (table.harmonics_.empty()) {
        return std::unexpected(rush::Error{harmonicsCsv + ": no harmonic rows"});
    }
    std::sort(table.harmonics_.begin(), table.harmonics_.end(),
              [](const EngineHarmonicRow& a, const EngineHarmonicRow& b) { return a.order < b.order; });

    // --- 事件表 ---------------------------------------------------------------
    lines.clear();
    if (!ReadLines(eventsCsv, lines, why)) return std::unexpected(rush::Error{why});
    for (const std::string& line : lines) {
        if (StartsWithHash(line)) continue;
        const std::vector<std::string> cells = SplitCsv(line);
        if (cells.empty()) continue;
        if (cells[0] == "kind") continue;  // header
        if (cells.size() < 9) {
            return std::unexpected(rush::Error{
                eventsCsv + ": row needs kind,gain,noise_hz,noise_q,tone_hz,tone_decay_s,decay_s,"
                            "attack_s,note: '" + line + "'"});
        }
        EventRow row;
        row.kind = cells[0];
        if (!ParseFloat(cells[1], row.gain) || !ParseFloat(cells[2], row.noiseHz) ||
            !ParseFloat(cells[3], row.noiseQ) || !ParseFloat(cells[4], row.toneHz) ||
            !ParseFloat(cells[5], row.toneDecayS) || !ParseFloat(cells[6], row.decayS) ||
            !ParseFloat(cells[7], row.attackS)) {
            return std::unexpected(rush::Error{eventsCsv + ": bad number in row '" + line + "'"});
        }
        if (row.decayS <= 0.f || row.attackS < 0.f || row.gain <= 0.f) {
            return std::unexpected(rush::Error{eventsCsv + ": gain/decay out of range in row '" + line + "'"});
        }
        table.events_.push_back(row);
    }
    if (table.events_.empty()) {
        return std::unexpected(rush::Error{eventsCsv + ": no event rows"});
    }

    // --- 转速-响度曲线 -------------------------------------------------------
    lines.clear();
    if (!ReadLines(levelCsv, lines, why)) return std::unexpected(rush::Error{why});
    for (const std::string& line : lines) {
        if (StartsWithHash(line)) continue;
        const std::vector<std::string> cells = SplitCsv(line);
        if (!IsNumberRow(cells)) continue;  // header
        if (cells.size() < 2) {
            return std::unexpected(rush::Error{levelCsv + ": row needs rpm,gain_db: '" + line + "'"});
        }
        LevelPoint point;
        if (!ParseFloat(cells[0], point.rpm) || !ParseFloat(cells[1], point.gainDb)) {
            return std::unexpected(rush::Error{levelCsv + ": bad number in row '" + line + "'"});
        }
        table.level_.push_back(point);
    }
    if (table.level_.size() < 2) {
        return std::unexpected(rush::Error{levelCsv + ": need at least two points"});
    }
    std::sort(table.level_.begin(), table.level_.end(),
              [](const LevelPoint& a, const LevelPoint& b) { return a.rpm < b.rpm; });

    return table;
}

}  // namespace apex
