/*****************************************************************************\
  The emulated FXPAK's SD card: one folder on the host computer, served with
  FAT's behaviour, for the file opcodes of the USB command protocol (fxpak.cpp).

  Containment: every path is checked against the rules of check_path, and
  resolved one component at a time from the root folder. Symbolic links,
  junctions and other reparse points, and anything that is neither a regular
  file nor a folder, are treated as missing. The root itself is resolved once,
  by init(), and may be a link.

  Capacity: set_capacity() makes the folder a card of that size. Its used
  space is every regular file in the folder (links not followed), each
  rounded up to whole 32 KiB clusters; folders take none. Writes that would
  pass the capacity stop with RES_DISK_FULL. The used space is counted again
  on each free_space(), on each open for writing, and before a write is
  refused, so files the user copies in or removes count from then on.

  Kept apart from the protocol code so that it can be reviewed on its own.
  Not thread-safe: the device thread is its only user.
\*****************************************************************************/

#ifndef SANDBOX_FS_H
#define SANDBOX_FS_H

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace sandbox_fs
{

// UTF-8 <-> path conversions that compile as C++17 (u8string() returns
// std::string) and as C++20 (it returns std::u8string; u8path is deprecated).
inline std::string path_to_utf8(const std::filesystem::path &p)
{
    auto s = p.u8string();
    return std::string(s.begin(), s.end());
}

inline std::filesystem::path path_from_utf8(const std::string &s)
{
#if defined(__cpp_char8_t)
    return std::filesystem::path(std::u8string(s.begin(), s.end()));
#else
    return std::filesystem::u8path(s);
#endif
}

/* FatFs FRESULT values, and BAD_PATH and DISK_FULL as results */
enum Result : int
{
    FR_OK = 0,
    FR_DISK_ERR = 1,
    FR_INT_ERR = 2,
    FR_NOT_READY = 3,
    FR_NO_FILE = 4,
    FR_NO_PATH = 5,
    FR_INVALID_NAME = 6,
    FR_DENIED = 7,
    FR_EXIST = 8,
    FR_INVALID_OBJECT = 9,
    FR_WRITE_PROTECTED = 10,
    FR_NO_FILESYSTEM = 13,
    FR_LOCKED = 16,
    FR_TOO_MANY_OPEN_FILES = 18,
    RES_BAD_PATH = 0x100,
    RES_DISK_FULL = 0x101,
};

enum : uint8_t
{
    AM_RDO = 0x01,
    AM_HID = 0x02,
    AM_SYS = 0x04,
    AM_DIR = 0x10,
    AM_ARC = 0x20,
};

/* limits: handles, open files and folders, path length, the most bytes per
   read or write call and per CRC request */
const uint8_t MAX_HANDLES = 8;
const uint8_t MAX_FILES = 2;
const uint8_t MAX_DIRS = 2;
const uint16_t MAX_PATH_CHARS = 255;
const uint16_t MAX_IO = 4096;
const uint32_t MAX_CRC = 65536;
const uint32_t CLUSTER_BYTES = 32768;

struct Entry
{
    uint32_t size = 0;
    uint16_t fdate = 0, ftime = 0;
    uint8_t attr = 0;
    std::string name; /* UTF-8 */
};

typedef std::vector<std::string> Path; /* components; empty for "/" */

/* An absolute path in UTF-8, "/" or "/a/b": false if it breaks the rules.
   Each component is 1-255 characters of code page 1252, not "." or "..",
   with no trailing space or dot, and none of "*:<>?\| or control
   characters. Also rejects Windows device names (CON, NUL, COM1, ...),
   which an emulated device refuses on every platform. */
bool check_path(const uint8_t *p, size_t n, Path &out);

/* FatFs's names are code page 1252 bytes (ffconf.h _CODE_PAGE 1252, no
   _LFN_UNICODE); the host's are UTF-8. False if a byte is one of the five
   code page 1252 leaves undefined, or a character has no code page 1252
   byte. */
bool cp1252_to_utf8(const uint8_t *p, size_t n, std::string &out);
bool utf8_to_cp1252(const std::string &s, std::string &out);

/* FAT's case-insensitive comparison under code page 1252. */
bool name_equal(const std::string &a, const std::string &b);

class Fs
{
  public:
    ~Fs() { close_all(); }

    /* Resolve the root folder once. On failure, err says why. */
    bool init(const std::string &root, std::string &err);
    /* The card's size in bytes; 0 (the default) means the host volume's. */
    void set_capacity(uint64_t bytes) { capacity = bytes / CLUSTER_BYTES; }
    bool enabled() const { return on; }
    const std::filesystem::path &root_path() const { return root; }

    int stat(const Path &p, Entry &e);
    int mkdir(const Path &p, bool exist_ok, bool parents);
    int remove(const Path &p);
    int rename(const Path &from, const Path &to, bool replace);
    int set_info(const Path &p, bool set_time, uint16_t fdate, uint16_t ftime, bool set_attr, uint8_t attr, uint8_t mask);
    /* With a capacity: total is the capacity, free what the card's files
       leave of it (0 if they use more), and never more than the host
       volume has free. Without: the host volume's. */
    void free_space(uint32_t &cluster_bytes, uint32_t &total, uint32_t &free_clusters);

    /* BOOT: the host path of the file at p, and its entry, as a reader
       would open it: FR_LOCKED while a handle has it open for writing. A
       folder gives FR_OK with AM_DIR set in e.attr. */
    int boot_file(const Path &p, Entry &e, std::filesystem::path &host);
    /* INFO: the path of a host file inside the root, as "/a/b.sfc" (UTF-8);
       false if it is outside, or the filesystem is off. */
    bool path_inside(const std::filesystem::path &file, std::string &out) const;

    /* handles: the caller checks IDs and kinds with these first */
    bool in_use(uint8_t id) const { return id < MAX_HANDLES && handles[id].kind != K_NONE; }
    bool is_dir(uint8_t id) const { return handles[id].kind == K_DIR; }
    uint8_t mode(uint8_t id) const { return handles[id].mode; }
    int open_count(bool dirs) const;

    int open_file(uint8_t id, const Path &p, uint8_t mode, uint32_t &size);
    int open_dir(uint8_t id, const Path &p);
    int close(uint8_t id);
    void close_all();

    uint32_t file_size(uint8_t id) const { return handles[id].size; }
    int read(uint8_t id, uint32_t offset, uint8_t *buf, uint32_t n, uint32_t &got);
    /* RES_DISK_FULL with put < n when the card's capacity or the host
       volume fills up */
    int write(uint8_t id, uint32_t offset, const uint8_t *buf, uint32_t n, uint32_t &put);
    int flush(uint8_t id);
    int truncate(uint8_t id, uint32_t size);
    /* the next entry without consuming it; false at the end */
    bool dir_peek(uint8_t id, const Entry *&e) const;
    void dir_next(uint8_t id) { handles[id].next++; }

  private:
    enum Kind { K_NONE, K_FILE, K_DIR };
    struct Handle
    {
        Kind kind = K_NONE;
        uint8_t mode = 0;
        int fd = -1;
        uint32_t size = 0;
        bool written = false;
        std::string key; /* lock key */
        std::vector<Entry> list;
        size_t next = 0;
    };

    bool on = false;
    std::filesystem::path root;
    uint64_t capacity = 0; /* clusters; 0: no limit */
    uint64_t used = 0;     /* clusters, as last counted and kept up to date by write/truncate */
    Handle handles[MAX_HANDLES];

    int resolve(const Path &p, size_t count, std::filesystem::path &out, bool &is_dir);
    int find_child(const std::filesystem::path &dir, const std::string &name, std::filesystem::path &out, bool &is_dir);
    int lock_state(const std::string &key, int &readers, int &writers) const;
    bool locked(const std::string &key) const;
    void count_used();
    uint64_t room() const { return used < capacity ? capacity - used : 0; }
    bool entry_for(const std::filesystem::path &p, const std::string &name, Entry &e);
};

} // namespace sandbox_fs

#endif
