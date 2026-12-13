/*****************************************************************************\
  Tests of sandbox_fs, the emulated FXPAK's SD card. Not part of the
  emulator build. On macOS or Linux:

    c++ -std=c++17 -o /tmp/sandbox_fs_test sandbox_fs.cpp sandbox_fs_test.cpp
    /tmp/sandbox_fs_test

  It works in a new temporary folder, which it removes again.
\*****************************************************************************/

#include "sandbox_fs.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <random>
#include <string>
#ifndef _WIN32
#include <sys/stat.h>
#endif

namespace fs = std::filesystem;
using namespace sandbox_fs;

static int failures = 0;

#define CHECK(cond)                                                       \
    do                                                                    \
    {                                                                     \
        if (!(cond))                                                      \
        {                                                                 \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                                   \
        }                                                                 \
    } while (0)

static Path P(const char *s)
{
    Path p;
    if (!check_path((const uint8_t *)s, strlen(s), p))
        fprintf(stderr, "bad test path %s\n", s);
    return p;
}

static bool valid(const char *s)
{
    Path p;
    return check_path((const uint8_t *)s, strlen(s), p);
}

static void write_file(const fs::path &p, const std::string &data)
{
    std::ofstream(p, std::ios::binary) << data;
}

static std::vector<std::string> list(Fs &sd, const char *dir)
{
    std::vector<std::string> names;
    CHECK(sd.open_dir(7, P(dir)) == FR_OK);
    const Entry *e;
    while (sd.dir_peek(7, e))
    {
        names.push_back(e->name);
        sd.dir_next(7);
    }
    sd.close(7);
    std::sort(names.begin(), names.end());
    return names;
}

int main()
{
    // paths (the full vector list is in the sd2snes repo's utils/remex_paths.json)
    CHECK(valid("/"));
    CHECK(valid("/roms/Zelda.sfc"));
    CHECK(valid("/Pok\xC3\xA9mon"));
    CHECK(valid("/\xE2\x82\xAC")); // €
    CHECK(!valid(""));
    CHECK(!valid("roms"));
    CHECK(!valid("/a/"));
    CHECK(!valid("//"));
    CHECK(!valid("/.."));
    CHECK(!valid("/a/./b"));
    CHECK(!valid("/a."));
    CHECK(!valid("/a "));
    CHECK(!valid("/a\\b"));
    CHECK(!valid("/c:"));
    CHECK(!valid("/a\x01"));
    CHECK(!valid("/\xC2\x80"));     // U+0080
    CHECK(!valid("/\xC4\x80"));     // U+0100
    CHECK(!valid("/\xC0\xAF"));     // overlong
    CHECK(!valid("/\xED\xA0\x80")); // surrogate
    CHECK(!valid("/\xC3"));         // truncated
    CHECK(!valid("/CON"));
    CHECK(!valid("/con.txt"));
    CHECK(!valid("/a/Lpt9.x.y"));
    CHECK(!valid("/NUL .txt"));
    CHECK(valid("/CONSOLE"));
    CHECK(valid("/COM0"));
    CHECK(valid(("/" + std::string(254, 'a')).c_str()));
    CHECK(!valid(("/" + std::string(255, 'a')).c_str()));
    CHECK(name_equal("Zelda.SFC", "zelda.sfc"));
    CHECK(name_equal("\xC3\xBF", "\xC5\xB8")); // ÿ Ÿ
    CHECK(!name_equal("a", "ab"));

    std::mt19937 rng(std::random_device{}());
    fs::path tmp = fs::temp_directory_path() / ("sandbox_fs_test_" + std::to_string(rng()));
    fs::path root = tmp / "root", outside = tmp / "outside";
    fs::create_directories(root / "dir" / "sub");
    fs::create_directories(outside / "secret_dir");
    write_file(root / "File.txt", "hello");
    write_file(root / "dir" / "x.bin", "12345");
    write_file(outside / "secret.txt", "secret");
    write_file(outside / "secret_dir" / "s.txt", "secret");
#ifndef _WIN32
    fs::create_symlink(outside / "secret.txt", root / "link.txt");
    fs::create_symlink(outside / "secret_dir", root / "linkdir");
    fs::create_symlink(root / "File.txt", root / "inside_link.txt");
    mkfifo((root / "fifo").c_str(), 0600);
    write_file(root / "bad:name", "x");
    write_file(root / "trailing.", "x");
#endif
    // the root itself may be a link
    fs::path root_link = tmp / "root_link";
#ifndef _WIN32
    fs::create_directory_symlink(root, root_link);
#else
    root_link = root;
#endif

    {
        Fs sd;
        std::string err;
        CHECK(!sd.init(path_to_utf8(tmp / "missing"), err));
        CHECK(!sd.init(path_to_utf8(root / "File.txt"), err));
        CHECK(sd.init(path_to_utf8(root_link), err));

        Entry e;
        CHECK(sd.stat(P("/"), e) == FR_OK && e.attr == AM_DIR && e.name.empty());
        CHECK(sd.stat(P("/file.TXT"), e) == FR_OK && e.name == "File.txt" && e.size == 5 && e.fdate != 0);
        CHECK(sd.stat(P("/DIR"), e) == FR_OK && e.attr == AM_DIR);
        CHECK(sd.stat(P("/nope"), e) == FR_NO_FILE);
        CHECK(sd.stat(P("/nope/x"), e) == FR_NO_PATH);
        CHECK(sd.stat(P("/File.txt/x"), e) == FR_NO_PATH);
#ifndef _WIN32
        // links, FIFOs and names that cannot be paths do not exist
        CHECK(sd.stat(P("/link.txt"), e) == FR_NO_FILE);
        CHECK(sd.stat(P("/inside_link.txt"), e) == FR_NO_FILE);
        CHECK(sd.stat(P("/linkdir"), e) == FR_NO_FILE);
        CHECK(sd.stat(P("/linkdir/s.txt"), e) == FR_NO_PATH);
        CHECK(sd.stat(P("/fifo"), e) == FR_NO_FILE);
        uint32_t lsize;
        CHECK(sd.open_file(0, P("/link.txt"), 1, lsize) == FR_NO_FILE);
        // mode 3 creates a file of that name: it must not follow the link
        CHECK(sd.open_file(0, P("/link.txt"), 2 | (3 << 2), lsize) != FR_OK);
        sd.close_all();
        CHECK(fs::is_symlink(root / "link.txt"));
        CHECK(sd.open_dir(1, P("/linkdir")) == FR_NO_PATH);
        CHECK(sd.remove(P("/link.txt")) == FR_NO_FILE);
        CHECK(fs::exists(outside / "secret.txt"));
        CHECK(sd.rename(P("/File.txt"), P("/linkdir/stolen.txt"), false) == FR_NO_PATH);
        CHECK(sd.mkdir(P("/linkdir/new"), false, false) == FR_NO_PATH);
        CHECK(!fs::exists(outside / "secret_dir" / "new"));
        auto names = list(sd, "/");
        CHECK(names.size() == 2 && names[0] == "File.txt" && names[1] == "dir");
#endif

        // files
        uint32_t size = 0;
        CHECK(sd.open_file(0, P("/new.bin"), 1, size) == FR_NO_FILE);
        CHECK(sd.open_file(0, P("/new.bin"), 3 | (1 << 2), size) == FR_OK && size == 0);
        uint32_t put = 0, got = 0;
        CHECK(sd.write(0, 0, (const uint8_t *)"abcdef", 6, put) == FR_OK && put == 6);
        uint8_t buf[16];
        CHECK(sd.read(0, 2, buf, 16, got) == FR_OK && got == 4 && memcmp(buf, "cdef", 4) == 0);
        CHECK(sd.read(0, 6, buf, 16, got) == FR_OK && got == 0);
        CHECK(sd.truncate(0, 3) == FR_OK && sd.file_size(0) == 3);
        // locking: one writer, or many readers
        CHECK(sd.open_file(1, P("/NEW.bin"), 1, size) == FR_LOCKED);
        CHECK(sd.remove(P("/new.bin")) == FR_LOCKED);
        CHECK(sd.rename(P("/new.bin"), P("/n2.bin"), false) == FR_LOCKED);
        CHECK(sd.close(0) == FR_OK);
        CHECK(sd.open_file(0, P("/new.bin"), 1, size) == FR_OK && size == 3);
        CHECK(sd.open_file(1, P("/new.bin"), 1, size) == FR_OK);
        CHECK(sd.open_file(2, P("/new.bin"), 2, size) == FR_LOCKED);
        sd.close_all();
        CHECK(sd.open_file(0, P("/new.bin"), 2 | (1 << 2), size) == FR_EXIST);
        CHECK(sd.open_file(0, P("/dir"), 1, size) == FR_DENIED);
        CHECK(sd.open_file(0, P("/nodir/x"), 2 | (3 << 2), size) == FR_NO_PATH);

        // folders
        CHECK(sd.mkdir(P("/a/b"), false, false) == FR_NO_PATH);
        CHECK(sd.mkdir(P("/a/b"), false, true) == FR_OK);
        CHECK(sd.mkdir(P("/A/B"), false, false) == FR_EXIST);
        CHECK(sd.mkdir(P("/A/B"), true, false) == FR_OK);
        CHECK(sd.mkdir(P("/new.bin"), true, false) == FR_EXIST);
        CHECK(sd.remove(P("/a")) == FR_DENIED);
        CHECK(sd.open_dir(0, P("/a/b")) == FR_OK);
        CHECK(sd.remove(P("/a/b")) == FR_LOCKED);
        sd.close(0);
        CHECK(sd.remove(P("/a/b")) == FR_OK);

        // renames
        CHECK(sd.rename(P("/new.bin"), P("/a/moved.bin"), false) == FR_OK);
        CHECK(fs::exists(root / "a" / "moved.bin"));
        CHECK(sd.rename(P("/a/moved.bin"), P("/a/MOVED.bin"), false) == FR_OK);
        CHECK(sd.stat(P("/a/moved.bin"), e) == FR_OK && e.name == "MOVED.bin");
        CHECK(sd.rename(P("/a/MOVED.bin"), P("/File.txt"), false) == FR_EXIST);
        CHECK(sd.rename(P("/a/MOVED.bin"), P("/dir"), true) == FR_EXIST);
        CHECK(sd.rename(P("/a/MOVED.bin"), P("/File.txt"), true) == FR_OK);
        CHECK(sd.stat(P("/File.txt"), e) == FR_OK && e.size == 3);
        CHECK(sd.rename(P("/missing"), P("/x"), false) == FR_NO_FILE);
        CHECK(sd.rename(P("/File.txt"), P("/missing/x"), false) == FR_NO_PATH);

        // set info
        CHECK(sd.set_info(P("/File.txt"), true, (uint16_t)((2020 - 1980) << 9 | 6 << 5 | 15), (uint16_t)(12 << 11 | 34 << 5 | 28), false, 0, 0) == FR_OK);
        CHECK(sd.stat(P("/File.txt"), e) == FR_OK && e.fdate == ((2020 - 1980) << 9 | 6 << 5 | 15) && e.ftime == (12 << 11 | 34 << 5 | 28));
#ifndef _WIN32
        CHECK(sd.set_info(P("/File.txt"), false, 0, 0, true, AM_RDO, AM_RDO) == FR_OK);
        CHECK(sd.stat(P("/File.txt"), e) == FR_OK && (e.attr & AM_RDO));
        CHECK(sd.open_file(0, P("/File.txt"), 2, size) == FR_DENIED);
        CHECK(sd.remove(P("/File.txt")) == FR_DENIED);
        CHECK(sd.set_info(P("/File.txt"), false, 0, 0, true, 0, AM_RDO) == FR_OK);
#endif

        uint32_t cb, total, free_c;
        sd.free_space(cb, total, free_c);
        CHECK(cb == CLUSTER_BYTES && total > 0 && free_c <= total);
    }

    {
        // a card of 4 clusters
        fs::path card = tmp / "card";
        fs::create_directories(card / "d");
        write_file(card / "d" / "one.bin", std::string(CLUSTER_BYTES + 1, 'x')); // 2 clusters
#ifndef _WIN32
        // links are not counted
        fs::create_symlink(outside / "secret.txt", card / "link.txt");
        fs::create_directory_symlink(tmp / "root", card / "linkdir");
#endif
        Fs sd;
        std::string err;
        CHECK(sd.init(path_to_utf8(card), err));
        sd.set_capacity(4 * CLUSTER_BYTES);
        uint32_t cb, total, free_c;
        sd.free_space(cb, total, free_c);
        CHECK(cb == CLUSTER_BYTES && total == 4 && free_c == 2);

        uint32_t size, put;
        std::string data(CLUSTER_BYTES, 'y');
        const uint8_t *b = (const uint8_t *)data.data();
        CHECK(sd.open_file(0, P("/two.bin"), 2 | (1 << 2), size) == FR_OK);
        CHECK(sd.write(0, 0, b, 100, put) == FR_OK && put == 100);
        // growing within the last cluster
        CHECK(sd.write(0, 100, b, CLUSTER_BYTES - 100, put) == FR_OK && put == CLUSTER_BYTES - 100);
        // a write that passes the capacity stops at it
        CHECK(sd.write(0, CLUSTER_BYTES - 10, b, 1000, put) == FR_OK); // ends in cluster 2: still fits
        CHECK(sd.write(0, 990 + CLUSTER_BYTES, b, CLUSTER_BYTES, put) == RES_DISK_FULL &&
              put == CLUSTER_BYTES - 990 && sd.file_size(0) == 2 * CLUSTER_BYTES);
        CHECK(sd.write(0, 2 * CLUSTER_BYTES, b, 1, put) == RES_DISK_FULL && put == 0);
        // overwriting is not growth
        CHECK(sd.write(0, 0, b, 1000, put) == FR_OK && put == 1000);
        sd.free_space(cb, total, free_c);
        CHECK(total == 4 && free_c == 0);
        // truncating frees clusters
        CHECK(sd.truncate(0, CLUSTER_BYTES) == FR_OK);
        CHECK(sd.write(0, CLUSTER_BYTES, b, 10, put) == FR_OK && put == 10);
        sd.free_space(cb, total, free_c);
        CHECK(free_c == 0);
        CHECK(sd.truncate(0, 1) == FR_OK);
        sd.free_space(cb, total, free_c);
        CHECK(free_c == 1);
        // removing a file outside the device frees its clusters
        fs::remove(card / "d" / "one.bin");
        std::string two(2 * CLUSTER_BYTES, 'z');
        CHECK(sd.write(0, 1, (const uint8_t *)two.data(), (uint32_t)two.size(), put) == FR_OK && put == two.size());
        sd.close_all();
        sd.free_space(cb, total, free_c);
        CHECK(free_c == 1);

        // a capacity below what is stored: no free space, no growth, nothing deleted
        sd.set_capacity(1 * CLUSTER_BYTES);
        sd.free_space(cb, total, free_c);
        CHECK(total == 1 && free_c == 0);
        CHECK(sd.open_file(0, P("/two.bin"), 2, size) == FR_OK && size == 2 * CLUSTER_BYTES + 1);
        CHECK(sd.write(0, 0, b, 10, put) == FR_OK && put == 10);
        CHECK(sd.write(0, size, b, CLUSTER_BYTES, put) == RES_DISK_FULL && put == CLUSTER_BYTES - 1);
        CHECK(sd.write(0, 3 * CLUSTER_BYTES, b, 1, put) == RES_DISK_FULL && put == 0);
        sd.close_all();
        CHECK(fs::file_size(card / "two.bin") == 3 * CLUSTER_BYTES);
    }

    std::error_code ec;
    fs::remove_all(tmp, ec);
    if (failures)
    {
        fprintf(stderr, "%d failures\n", failures);
        return 1;
    }
    printf("ok\n");
    return 0;
}
