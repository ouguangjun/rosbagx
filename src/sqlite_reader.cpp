#include "internal.hpp"

#include <algorithm>
#include <filesystem>
#include <memory>

#include <sqlite3.h>

namespace rosbagx::detail {
namespace {

using Database = std::unique_ptr<sqlite3, decltype(&sqlite3_close)>;

Database open_database(const std::string& path) {
    sqlite3* raw = nullptr;
    const int result = sqlite3_open_v2(path.c_str(), &raw, SQLITE_OPEN_READONLY, nullptr);
    Database db(raw, sqlite3_close);
    if (result != SQLITE_OK) throw Error("cannot read " + path + ": " + sqlite3_errmsg(raw));
    return db;
}

class Query {
public:
    Query(const Database& db, const std::string& sql) {
        sqlite3_stmt* raw = nullptr;
        if (sqlite3_prepare_v2(db.get(), sql.c_str(), -1, &raw, nullptr) != SQLITE_OK)
            throw Error(sqlite3_errmsg(db.get()));
        stmt_.reset(raw);
    }

    bool next() {
        const int result = sqlite3_step(stmt_.get());
        if (result == SQLITE_DONE) return false;
        if (result != SQLITE_ROW) throw Error(sqlite3_errmsg(sqlite3_db_handle(stmt_.get())));
        return true;
    }

    std::int64_t number(int col) const { return sqlite3_column_int64(stmt_.get(), col); }
    std::string text(int col) const {
        const auto* value = sqlite3_column_text(stmt_.get(), col);
        return value ? reinterpret_cast<const char*>(value) : "";
    }
    const std::uint8_t* data(int col) const {
        return static_cast<const std::uint8_t*>(sqlite3_column_blob(stmt_.get(), col));
    }
    int size(int col) const { return sqlite3_column_bytes(stmt_.get(), col); }

private:
    std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)> stmt_{nullptr, sqlite3_finalize};
};

Timestamp timestamp(std::int64_t ns) {
    if (ns < 0 || ns / 1000000000 > UINT32_MAX) throw Error("bag timestamp outside supported range");
    return {static_cast<std::uint32_t>(ns / 1000000000), static_cast<std::uint32_t>(ns % 1000000000)};
}

}  // namespace

void open_sqlite(BagInfo& info, std::vector<ConnectionInfo>& connections) {
    namespace fs = std::filesystem;
    auto file = fs::u8path(info.path);
    if (fs::is_directory(file)) {
        const auto directory = file;
        file.clear();
        for (const auto& entry : fs::directory_iterator(directory)) {
            if (entry.path().extension() != ".db3") continue;
            if (!file.empty()) throw Error("multiple .db3 files, specify one file explicitly");
            file = entry.path();
        }
        if (file.empty()) throw Error("no .db3 file in " + info.path);
    }

    info.storage = Storage::Sqlite3;
    info.path = file.u8string();
    info.file_size = fs::file_size(file);
    auto db = open_database(info.path);
    info.indexed = Query(db, "SELECT 1 FROM sqlite_master WHERE type='index' AND tbl_name='messages'").next();

    std::map<std::string, std::string> definitions;
    if (Query(db, "SELECT 1 FROM sqlite_master WHERE name='message_definitions'").next()) {
        Query rows(db, "SELECT topic_type, encoded_message_definition FROM message_definitions "
                       "WHERE encoding='ros2msg'");
        while (rows.next()) definitions[short_type(rows.text(0))] = rows.text(1);
    }

    Query topics(db, "SELECT id, name, type, serialization_format FROM topics ORDER BY id");
    while (topics.next()) {
        if (topics.number(0) < 0 || topics.number(0) > UINT32_MAX) throw Error("invalid SQLite topic id");
        ConnectionInfo topic;
        topic.id = static_cast<std::uint32_t>(topics.number(0));
        topic.topic = topics.text(1);
        topic.datatype = short_type(topics.text(2));
        topic.serialization_format = topics.text(3);
        topic.message_definition = definitions[topic.datatype];
        connections.push_back(std::move(topic));
    }
}

void sqlite_statistics(BagInfo& info, std::vector<ConnectionInfo>& connections) {
    auto db = open_database(info.path);
    Query rows(db, "SELECT topic_id, count(*), min(timestamp), max(timestamp) FROM messages GROUP BY topic_id");
    std::uint64_t total = 0;
    while (rows.next()) {
        const auto first = timestamp(rows.number(2));
        const auto last = timestamp(rows.number(3));
        if (!total || first.nanoseconds() < info.start_time.nanoseconds()) info.start_time = first;
        if (!total || last.nanoseconds() > info.end_time.nanoseconds()) info.end_time = last;
        total += rows.number(1);
        for (auto& topic : connections) {
            if (topic.id == rows.number(0)) topic.message_count = rows.number(1);
        }
    }
    info.message_count = total;
}

void read_sqlite(const BagInfo& info, const std::vector<ConnectionInfo>& connections,
                 const MessageFilter& filter,
                 const std::function<bool(const ConnectionInfo&, Timestamp, const std::uint8_t*, std::size_t)>& visit) {
    std::map<std::uint32_t, const ConnectionInfo*> selected;
    std::string ids;
    for (const auto& topic : connections) {
        if (!filter.topics.empty() &&
            std::find(filter.topics.begin(), filter.topics.end(), topic.topic) == filter.topics.end()) continue;
        selected.emplace(topic.id, &topic);
        if (!ids.empty()) ids += ",";
        ids += std::to_string(topic.id);
    }
    if (selected.empty() || filter.start_time_ns > INT64_MAX) return;

    auto db = open_database(info.path);
    // Only numeric values enter the query. Avoid fetching image and cloud blobs for unrelated topics.
    const auto end = std::min<std::uint64_t>(filter.end_time_ns, INT64_MAX);
    Query rows(db, "SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN (" + ids +
                   ") AND timestamp BETWEEN " + std::to_string(filter.start_time_ns) + " AND " +
                   std::to_string(end) + " ORDER BY timestamp, id");
    while (rows.next()) {
        const auto& topic = *selected.at(static_cast<std::uint32_t>(rows.number(0)));
        if (!visit(topic, timestamp(rows.number(1)), rows.data(2), rows.size(2))) break;
    }
}

}  // namespace rosbagx::detail
