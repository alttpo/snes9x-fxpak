/*****************************************************************************\
  The emulated FXPAK's SD card. See sandbox_fs.h.
\*****************************************************************************/

#include "sandbox_fs.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <ctime>
#include <iterator>
#include <system_error>

#include <fcntl.h>
#include <sys/stat.h>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <io.h>
#include <share.h>
#else
#include <unistd.h>
#endif

namespace fs = std::filesystem;

namespace sandbox_fs
{

/*****************************************************************************
 * names and paths
 *****************************************************************************/

/* code page 1252 bytes $80-$9F; 0 marks the five undefined ones */
static const uint16_t cp1252_high[32] = {
    0x20AC, 0, 0x201A, 0x0192, 0x201E, 0x2026, 0x2020, 0x2021,
    0x02C6, 0x2030, 0x0160, 0x2039, 0x0152, 0, 0x017D, 0,
    0, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014,
    0x02DC, 0x2122, 0x0161, 0x203A, 0x0153, 0, 0x017E, 0x0178,
};

static bool in_cp1252(uint32_t c)
{
    if (c < 0x80 || (c >= 0xA0 && c <= 0xFF))
        return true;
    for (uint16_t h : cp1252_high)
        if (h && h == c)
            return true;
    return false;
}

/* Decode one UTF-8 character; 0 on invalid input (overlong, surrogate,
   truncated, out of range). */
static size_t utf8_decode(const uint8_t *p, size_t n, uint32_t &c)
{
    if (n == 0)
        return 0;
    uint8_t b = p[0];
    size_t len;
    uint32_t min;
    if (b < 0x80) { c = b; return 1; }
    else if ((b & 0xE0) == 0xC0) { len = 2; c = b & 0x1F; min = 0x80; }
    else if ((b & 0xF0) == 0xE0) { len = 3; c = b & 0x0F; min = 0x800; }
    else if ((b & 0xF8) == 0xF0) { len = 4; c = b & 0x07; min = 0x10000; }
    else return 0;
    if (n < len)
        return 0;
    for (size_t i = 1; i < len; i++)
    {
        if ((p[i] & 0xC0) != 0x80)
            return 0;
        c = (c << 6) | (p[i] & 0x3F);
    }
    if (c < min || c > 0x10FFFF || (c >= 0xD800 && c <= 0xDFFF))
        return 0;
    return len;
}

static void utf8_put(std::string &out, uint32_t c)
{
    if (c < 0x80)
        out += (char)c;
    else if (c < 0x800)
    {
        out += (char)(0xC0 | (c >> 6));
        out += (char)(0x80 | (c & 0x3F));
    }
    else
    {
        out += (char)(0xE0 | (c >> 12));
        out += (char)(0x80 | ((c >> 6) & 0x3F));
        out += (char)(0x80 | (c & 0x3F));
    }
}

bool cp1252_to_utf8(const uint8_t *p, size_t n, std::string &out)
{
    out.clear();
    for (size_t i = 0; i < n; i++)
    {
        uint32_t c = p[i];
        if (c >= 0x80 && c < 0xA0)
        {
            c = cp1252_high[c - 0x80];
            if (!c)
                return false;
        }
        utf8_put(out, c);
    }
    return true;
}

bool utf8_to_cp1252(const std::string &s, std::string &out)
{
    out.clear();
    const uint8_t *p = (const uint8_t *)s.data();
    size_t n = s.size();
    while (n)
    {
        uint32_t c;
        size_t len = utf8_decode(p, n, c);
        if (!len || !in_cp1252(c))
            return false;
        if (c >= 0x100)
        {
            for (uint32_t h = 0; h < 32; h++)
                if (cp1252_high[h] == c)
                    c = 0x80 + h;
        }
        out += (char)c;
        p += len;
        n -= len;
    }
    return true;
}

/* FatFs's upper-casing for code page 1252 (ExCvt) */
static uint32_t fold(uint32_t c)
{
    if (c >= 'a' && c <= 'z')
        return c - 0x20;
    if (c >= 0xE0 && c <= 0xFE && c != 0xF7)
        return c - 0x20;
    if (c == 0xFF)
        return 0x178;
    if (c == 0x161 || c == 0x153 || c == 0x17E)
        return c - 1;
    return c;
}

bool name_equal(const std::string &a, const std::string &b)
{
    const uint8_t *pa = (const uint8_t *)a.data(), *pb = (const uint8_t *)b.data();
    size_t na = a.size(), nb = b.size();
    while (na && nb)
    {
        uint32_t ca, cb;
        size_t la = utf8_decode(pa, na, ca), lb = utf8_decode(pb, nb, cb);
        if (!la || !lb)
            return false;
        if (fold(ca) != fold(cb))
            return false;
        pa += la, na -= la;
        pb += lb, nb -= lb;
    }
    return na == 0 && nb == 0;
}

static bool device_name(const std::string &c)
{
    std::string base = c.substr(0, c.find('.'));
    // Windows also ignores trailing spaces before the extension
    while (!base.empty() && base.back() == ' ')
        base.pop_back();
    std::string up;
    for (char ch : base)
        up += (char)((ch >= 'a' && ch <= 'z') ? ch - 0x20 : ch);
    if (up == "CON" || up == "PRN" || up == "AUX" || up == "NUL" || up == "CONIN$" || up == "CONOUT$")
        return true;
    return up.size() == 4 && (up.compare(0, 3, "COM") == 0 || up.compare(0, 3, "LPT") == 0) &&
           up[3] >= '1' && up[3] <= '9';
}

/* One component: 1-255 characters, not . or .., no trailing space or dot,
   no forbidden characters, all in code page 1252. */
static bool check_name(const uint8_t *p, size_t n, size_t &chars)
{
    if (n == 0)
        return false;
    if ((n == 1 && p[0] == '.') || (n == 2 && p[0] == '.' && p[1] == '.'))
        return false;
    if (p[n - 1] == ' ' || p[n - 1] == '.')
        return false;
    chars = 0;
    for (size_t i = 0; i < n;)
    {
        uint32_t c;
        size_t len = utf8_decode(p + i, n - i, c);
        if (!len)
            return false;
        if (c < 0x20 || c == 0x7F || (c < 0x80 && strchr("\"*:<>?\\|", (int)c)))
            return false;
        if (!in_cp1252(c))
            return false;
        i += len;
        chars++;
    }
    if (chars > 255)
        return false;
    return !device_name(std::string((const char *)p, n));
}

bool check_path(const uint8_t *p, size_t n, Path &out)
{
    out.clear();
    if (n == 0 || p[0] != '/')
        return false;
    if (n == 1)
        return true;
    if (p[n - 1] == '/')
        return false;
    size_t total = 1;
    size_t start = 1;
    for (size_t i = 1; i <= n; i++)
    {
        if (i < n && p[i] != '/')
            continue;
        size_t chars;
        if (!check_name(p + start, i - start, chars))
            return false;
        total += chars + (i < n ? 1 : 0);
        out.emplace_back((const char *)p + start, i - start);
        start = i + 1;
    }
    return total <= MAX_PATH_CHARS;
}

/* A host name that can be shown as a path component. */
static bool valid_name(const std::string &name)
{
    size_t chars;
    return check_name((const uint8_t *)name.data(), name.size(), chars);
}

/*****************************************************************************
 * host errors and files
 *****************************************************************************/

static int map_error(const std::error_code &ec)
{
    std::error_condition c = ec.default_error_condition();
    if (c == std::errc::no_such_file_or_directory) return FR_NO_FILE;
    if (c == std::errc::not_a_directory) return FR_NO_PATH;
    if (c == std::errc::file_exists) return FR_EXIST;
    if (c == std::errc::permission_denied || c == std::errc::operation_not_permitted) return FR_DENIED;
    if (c == std::errc::directory_not_empty || c == std::errc::is_a_directory) return FR_DENIED;
    if (c == std::errc::no_space_on_device) return RES_DISK_FULL;
    if (c == std::errc::read_only_file_system) return FR_WRITE_PROTECTED;
    if (c == std::errc::device_or_resource_busy || c == std::errc::text_file_busy) return FR_LOCKED;
    if (c == std::errc::too_many_files_open || c == std::errc::too_many_files_open_in_system) return FR_TOO_MANY_OPEN_FILES;
    if (c == std::errc::filename_too_long || c == std::errc::invalid_argument) return FR_INVALID_NAME;
#ifdef _WIN32
    if (ec.category() == std::system_category() &&
        (ec.value() == ERROR_SHARING_VIOLATION || ec.value() == ERROR_LOCK_VIOLATION))
        return FR_LOCKED;
    if (ec.category() == std::system_category() &&
        (ec.value() == ERROR_DISK_FULL || ec.value() == ERROR_HANDLE_DISK_FULL))
        return RES_DISK_FULL;
#endif
    return FR_DISK_ERR;
}

static int map_errno(int e) { return map_error(std::error_code(e, std::generic_category())); }

enum OpenHow { OPEN_READ, OPEN_RW, OPEN_RW_CREATE, OPEN_RW_TRUNC, OPEN_RW_NEW };

static int os_open(const fs::path &p, OpenHow how, int &fd)
{
#ifdef _WIN32
    int flags = _O_BINARY | _O_NOINHERIT;
    switch (how)
    {
        case OPEN_READ: flags |= _O_RDONLY; break;
        case OPEN_RW: flags |= _O_RDWR; break;
        case OPEN_RW_CREATE: flags |= _O_RDWR | _O_CREAT; break;
        case OPEN_RW_TRUNC: flags |= _O_RDWR | _O_CREAT | _O_TRUNC; break;
        case OPEN_RW_NEW: flags |= _O_RDWR | _O_CREAT | _O_EXCL; break;
    }
    errno_t e = _wsopen_s(&fd, p.c_str(), flags, _SH_DENYNO, _S_IREAD | _S_IWRITE);
    if (e)
    {
        fd = -1;
        DWORD le = GetLastError();
        if (le == ERROR_SHARING_VIOLATION || le == ERROR_LOCK_VIOLATION)
            return FR_LOCKED;
        return map_errno(e);
    }
    return FR_OK;
#else
    int flags = O_CLOEXEC | O_NOFOLLOW;
    switch (how)
    {
        case OPEN_READ: flags |= O_RDONLY; break;
        case OPEN_RW: flags |= O_RDWR; break;
        case OPEN_RW_CREATE: flags |= O_RDWR | O_CREAT; break;
        case OPEN_RW_TRUNC: flags |= O_RDWR | O_CREAT | O_TRUNC; break;
        case OPEN_RW_NEW: flags |= O_RDWR | O_CREAT | O_EXCL; break;
    }
    fd = ::open(p.c_str(), flags, 0666);
    if (fd < 0)
        return errno == ELOOP ? FR_NO_FILE : map_errno(errno);
    return FR_OK;
#endif
}

static long long os_pread(int fd, void *buf, size_t n, uint64_t off)
{
#ifdef _WIN32
    if (_lseeki64(fd, (long long)off, SEEK_SET) < 0)
        return -1;
    return _read(fd, buf, (unsigned)n);
#else
    return ::pread(fd, buf, n, (off_t)off);
#endif
}

static long long os_pwrite(int fd, const void *buf, size_t n, uint64_t off)
{
#ifdef _WIN32
    if (_lseeki64(fd, (long long)off, SEEK_SET) < 0)
        return -1;
    return _write(fd, buf, (unsigned)n);
#else
    return ::pwrite(fd, buf, n, (off_t)off);
#endif
}

static int os_truncate(int fd, uint64_t size)
{
#ifdef _WIN32
    errno_t e = _chsize_s(fd, (long long)size);
    return e ? map_errno(e) : FR_OK;
#else
    return ::ftruncate(fd, (off_t)size) ? map_errno(errno) : FR_OK;
#endif
}

static bool os_size(int fd, uint64_t &size)
{
#ifdef _WIN32
    struct _stat64 st;
    if (_fstat64(fd, &st))
        return false;
#else
    struct stat st;
    if (fstat(fd, &st))
        return false;
#endif
    size = (uint64_t)st.st_size;
    return true;
}

static int os_close(int fd)
{
#ifdef _WIN32
    return _close(fd) ? map_errno(errno) : FR_OK;
#else
    return ::close(fd) ? map_errno(errno) : FR_OK;
#endif
}

static int os_sync(int fd)
{
#ifdef _WIN32
    return _commit(fd) ? map_errno(errno) : FR_OK;
#else
    return ::fsync(fd) ? map_errno(errno) : FR_OK;
#endif
}

/* Is this something the device may use: a regular file or a folder, not a
   link or reparse point? */
static bool usable(const fs::path &p, bool &is_dir)
{
    std::error_code ec;
    fs::file_status st = fs::symlink_status(p, ec);
    if (ec)
        return false;
    if (st.type() != fs::file_type::regular && st.type() != fs::file_type::directory)
        return false;
#ifdef _WIN32
    DWORD a = GetFileAttributesW(p.c_str());
    if (a == INVALID_FILE_ATTRIBUTES || (a & FILE_ATTRIBUTE_REPARSE_POINT))
        return false;
#endif
    is_dir = st.type() == fs::file_type::directory;
    return true;
}

/*****************************************************************************
 * FAT dates, times and attributes
 *****************************************************************************/

static std::chrono::system_clock::time_point to_system(fs::file_time_type t)
{
    using namespace std::chrono;
    return time_point_cast<system_clock::duration>(t - fs::file_time_type::clock::now() + system_clock::now());
}

static fs::file_time_type from_system(std::chrono::system_clock::time_point t)
{
    using namespace std::chrono;
    return time_point_cast<fs::file_time_type::duration>(t - system_clock::now() + fs::file_time_type::clock::now());
}

static void fat_time(fs::file_time_type ft, uint16_t &fdate, uint16_t &ftime)
{
    std::time_t t = std::chrono::system_clock::to_time_t(to_system(ft));
    struct tm tm;
#ifdef _WIN32
    if (localtime_s(&tm, &t))
#else
    if (!localtime_r(&t, &tm))
#endif
    {
        fdate = ftime = 0;
        return;
    }
    int year = tm.tm_year + 1900;
    if (year < 1980 || year > 2107)
    {
        fdate = ftime = 0;
        return;
    }
    fdate = (uint16_t)(((year - 1980) << 9) | ((tm.tm_mon + 1) << 5) | tm.tm_mday);
    ftime = (uint16_t)((tm.tm_hour << 11) | (tm.tm_min << 5) | (tm.tm_sec / 2));
}

static uint8_t host_attr(const fs::path &p, bool is_dir)
{
    uint8_t attr = is_dir ? AM_DIR : AM_ARC;
#ifdef _WIN32
    DWORD a = GetFileAttributesW(p.c_str());
    if (a != INVALID_FILE_ATTRIBUTES)
    {
        attr = is_dir ? AM_DIR : 0;
        if (a & FILE_ATTRIBUTE_READONLY) attr |= AM_RDO;
        if (a & FILE_ATTRIBUTE_HIDDEN) attr |= AM_HID;
        if (a & FILE_ATTRIBUTE_SYSTEM) attr |= AM_SYS;
        if (!is_dir && (a & FILE_ATTRIBUTE_ARCHIVE)) attr |= AM_ARC;
    }
#else
    std::error_code ec;
    fs::file_status st = fs::status(p, ec);
    if (!ec && !is_dir && (st.permissions() & fs::perms::owner_write) == fs::perms::none)
        attr |= AM_RDO;
#endif
    return attr;
}

bool Fs::entry_for(const fs::path &p, const std::string &name, Entry &e)
{
    bool is_dir;
    if (!usable(p, is_dir))
        return false;
    std::error_code ec;
    e = Entry();
    e.name = name;
    e.attr = host_attr(p, is_dir);
    if (!is_dir)
    {
        uintmax_t size = fs::file_size(p, ec);
        e.size = ec ? 0 : (uint32_t)std::min<uintmax_t>(size, 0xFFFFFFFFu);
    }
    fs::file_time_type t = fs::last_write_time(p, ec);
    if (!ec)
        fat_time(t, e.fdate, e.ftime);
    return true;
}

/*****************************************************************************
 * resolution
 *****************************************************************************/

bool Fs::init(const std::string &dir, std::string &err)
{
    std::error_code ec;
    fs::path p = fs::weakly_canonical(path_from_utf8(dir), ec);
    if (ec)
    {
        err = ec.message();
        return false;
    }
    if (!fs::is_directory(p, ec))
    {
        err = "not a folder";
        return false;
    }
    root = p;
    on = true;
    return true;
}

/* Find name in folder dir, matching case-insensitively; names that are not
   usable or not valid components do not count. */
int Fs::find_child(const fs::path &dir, const std::string &name, fs::path &out, bool &is_dir)
{
    std::error_code ec;
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
    {
        std::string n = path_to_utf8(it->path().filename());
        if (!name_equal(n, name) || !valid_name(n))
            continue;
        if (!usable(it->path(), is_dir))
            continue;
        out = it->path();
        return FR_OK;
    }
    if (ec)
        return map_error(ec);
    return FR_NO_FILE;
}

/* Resolve the first count components of p. A missing last component is
   FR_NO_FILE; a missing or non-folder one before it is FR_NO_PATH. */
int Fs::resolve(const Path &p, size_t count, fs::path &out, bool &is_dir)
{
    out = root;
    is_dir = true;
    for (size_t i = 0; i < count; i++)
    {
        if (!is_dir)
            return FR_NO_PATH;
        fs::path next;
        int r = find_child(out, p[i], next, is_dir);
        if (r == FR_NO_FILE && i + 1 < count)
            return FR_NO_PATH;
        if (r != FR_OK)
            return r;
        out = next;
    }
    return FR_OK;
}

/*****************************************************************************
 * locking: many readers or one writer, as FatFs's _FS_LOCK
 *****************************************************************************/

static std::string lock_key(const fs::path &p)
{
    return path_to_utf8(p.lexically_normal());
}

int Fs::lock_state(const std::string &key, int &readers, int &writers) const
{
    readers = writers = 0;
    for (const Handle &h : handles)
    {
        if (h.kind == K_NONE || h.key != key)
            continue;
        if (h.mode & 2)
            writers++;
        else
            readers++;
    }
    return readers + writers;
}

bool Fs::locked(const std::string &key) const
{
    int r, w;
    return lock_state(key, r, w) > 0;
}

int Fs::open_count(bool dirs) const
{
    int n = 0;
    for (const Handle &h : handles)
        if (h.kind == (dirs ? K_DIR : K_FILE))
            n++;
    return n;
}

/*****************************************************************************
 * operations
 *****************************************************************************/

int Fs::stat(const Path &p, Entry &e)
{
    if (p.empty())
    {
        e = Entry();
        e.attr = AM_DIR;
        return FR_OK;
    }
    fs::path hp;
    bool is_dir;
    int r = resolve(p, p.size(), hp, is_dir);
    if (r != FR_OK)
        return r;
    return entry_for(hp, path_to_utf8(hp.filename()), e) ? FR_OK : FR_NO_FILE;
}

int Fs::mkdir(const Path &p, bool exist_ok, bool parents)
{
    fs::path cur = root;
    for (size_t i = 0; i < p.size(); i++)
    {
        bool last = i + 1 == p.size();
        fs::path next;
        bool is_dir;
        int r = find_child(cur, p[i], next, is_dir);
        if (r == FR_OK)
        {
            if (last)
                return (is_dir && exist_ok) ? FR_OK : FR_EXIST;
            if (!is_dir)
                return FR_NO_PATH;
            cur = next;
            continue;
        }
        if (r != FR_NO_FILE)
            return r;
        if (!last && !parents)
            return FR_NO_PATH;
        next = cur / path_from_utf8(p[i]);
        std::error_code ec;
        if (!fs::create_directory(next, ec))
            return ec ? map_error(ec) : FR_EXIST;
        cur = next;
    }
    return FR_OK;
}

int Fs::remove(const Path &p)
{
    fs::path hp;
    bool is_dir;
    int r = resolve(p, p.size(), hp, is_dir);
    if (r != FR_OK)
        return r;
    if (locked(lock_key(hp)))
        return FR_LOCKED;
    if (host_attr(hp, is_dir) & AM_RDO)
        return FR_DENIED;
    std::error_code ec;
    if (is_dir && !fs::is_empty(hp, ec))
        return FR_DENIED;
    if (!fs::remove(hp, ec))
        return ec ? map_error(ec) : FR_NO_FILE;
    return FR_OK;
}

int Fs::rename(const Path &from, const Path &to, bool replace)
{
    fs::path src, dir, dst;
    bool src_dir, dir_dir, dst_dir;
    int r = resolve(from, from.size(), src, src_dir);
    if (r != FR_OK)
        return r;
    r = resolve(to, to.size() - 1, dir, dir_dir);
    if (r == FR_NO_FILE)
        r = FR_NO_PATH;
    if (r != FR_OK)
        return r;
    if (!dir_dir)
        return FR_NO_PATH;
    if (locked(lock_key(src)))
        return FR_LOCKED;

    std::error_code ec;
    r = find_child(dir, to.back(), dst, dst_dir);
    if (r == FR_OK && lock_key(dst) != lock_key(src))
    {
        if (!replace || dst_dir)
            return FR_EXIST;
        if (host_attr(dst, false) & AM_RDO)
            return FR_DENIED;
        if (locked(lock_key(dst)))
            return FR_LOCKED;
        if (!fs::remove(dst, ec))
            return ec ? map_error(ec) : FR_NO_FILE;
    }
    else if (r != FR_OK && r != FR_NO_FILE)
        return r;

    fs::path target = dir / path_from_utf8(to.back());
    if (r == FR_OK && lock_key(dst) == lock_key(src) && path_to_utf8(dst.filename()) != to.back())
    {
        // a change of case only: through a temporary name, for hosts whose
        // file systems are case-insensitive
        fs::path tmp = dir / path_from_utf8(to.back() + ".~fxpak-rename");
        fs::rename(src, tmp, ec);
        if (ec)
            return map_error(ec);
        src = tmp;
    }
    fs::rename(src, target, ec);
    return ec ? map_error(ec) : FR_OK;
}

int Fs::set_info(const Path &p, bool set_time, uint16_t fdate, uint16_t ftime, bool set_attr, uint8_t attr, uint8_t mask)
{
    fs::path hp;
    bool is_dir;
    int r = resolve(p, p.size(), hp, is_dir);
    if (r != FR_OK)
        return r;
    std::error_code ec;
    if (set_time)
    {
        struct tm tm = {};
        tm.tm_year = (fdate >> 9) + 80;
        tm.tm_mon = ((fdate >> 5) & 15) - 1;
        tm.tm_mday = fdate & 31;
        tm.tm_hour = ftime >> 11;
        tm.tm_min = (ftime >> 5) & 63;
        tm.tm_sec = (ftime & 31) * 2;
        tm.tm_isdst = -1;
        std::time_t t = std::mktime(&tm);
        if (t != (std::time_t)-1)
        {
            fs::last_write_time(hp, from_system(std::chrono::system_clock::from_time_t(t)), ec);
            if (ec)
                return map_error(ec);
        }
    }
    if (set_attr)
    {
#ifdef _WIN32
        DWORD a = GetFileAttributesW(hp.c_str());
        if (a == INVALID_FILE_ATTRIBUTES)
            return FR_DISK_ERR;
        const struct { uint8_t fat; DWORD win; } bits[] = {
            { AM_RDO, FILE_ATTRIBUTE_READONLY }, { AM_HID, FILE_ATTRIBUTE_HIDDEN },
            { AM_SYS, FILE_ATTRIBUTE_SYSTEM }, { AM_ARC, FILE_ATTRIBUTE_ARCHIVE },
        };
        for (auto &b : bits)
            if (mask & b.fat)
                a = (attr & b.fat) ? (a | b.win) : (a & ~b.win);
        if (!SetFileAttributesW(hp.c_str(), a))
            return map_error(std::error_code((int)GetLastError(), std::system_category()));
#else
        // only read-only has a host equivalent
        if ((mask & AM_RDO) && !is_dir)
        {
            fs::permissions(hp, fs::perms::owner_write,
                            (attr & AM_RDO) ? fs::perm_options::remove : fs::perm_options::add, ec);
            if (ec)
                return map_error(ec);
        }
#endif
    }
    return FR_OK;
}

static uint64_t clusters(uint64_t bytes)
{
    return (bytes + CLUSTER_BYTES - 1) / CLUSTER_BYTES;
}

/* The clusters of the files under dir, as the device sees them: links and
   special files are not followed or counted. */
static uint64_t count_dir(const fs::path &dir, int depth)
{
    uint64_t n = 0;
    std::error_code ec;
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
    {
        bool is_dir;
        if (!usable(it->path(), is_dir))
            continue;
        if (is_dir)
        {
            if (depth < 64)
                n += count_dir(it->path(), depth + 1);
            continue;
        }
        std::error_code sec;
        uintmax_t size = fs::file_size(it->path(), sec);
        if (!sec)
            n += clusters(size);
    }
    return n;
}

void Fs::count_used()
{
    if (capacity)
        used = count_dir(root, 0);
}

void Fs::free_space(uint32_t &cluster_bytes, uint32_t &total, uint32_t &free_clusters)
{
    std::error_code ec;
    fs::space_info si = fs::space(root, ec);
    cluster_bytes = CLUSTER_BYTES;
    total = free_clusters = 0;
    uint64_t host_total = ec ? 0 : si.capacity / CLUSTER_BYTES;
    uint64_t host_free = ec ? 0 : si.available / CLUSTER_BYTES;
    if (capacity)
    {
        count_used();
        host_total = capacity;
        host_free = std::min(host_free, room());
    }
    total = (uint32_t)std::min<uint64_t>(host_total, 0xFFFFFFFFu);
    free_clusters = (uint32_t)std::min<uint64_t>(host_free, 0xFFFFFFFFu);
}

int Fs::boot_file(const Path &p, Entry &e, fs::path &host)
{
    bool is_dir;
    int r = resolve(p, p.size(), host, is_dir);
    if (r != FR_OK)
        return r;
    if (!entry_for(host, path_to_utf8(host.filename()), e))
        return FR_NO_FILE;
    if (is_dir)
        return FR_OK;
    int readers, writers;
    lock_state(lock_key(host), readers, writers);
    return writers ? FR_LOCKED : FR_OK;
}

bool Fs::path_inside(const fs::path &file, std::string &out) const
{
    if (!on)
        return false;
    std::error_code ec;
    fs::path c = fs::weakly_canonical(file, ec);
    if (ec)
        return false;
    auto f = c.begin();
    for (auto r = root.begin(); r != root.end(); ++r, ++f)
    {
        // a trailing separator of the root gives an empty last element
        if (r->empty() && std::next(r) == root.end())
            break;
        if (f == c.end() || *f != *r)
            return false;
    }
    out.clear();
    for (; f != c.end(); ++f)
        out += "/" + path_to_utf8(*f);
    return !out.empty();
}

int Fs::open_file(uint8_t id, const Path &p, uint8_t mode, uint32_t &size)
{
    fs::path dir, hp;
    bool is_dir;
    int r = resolve(p, p.size() - 1, dir, is_dir);
    if (r == FR_NO_FILE)
        r = FR_NO_PATH;
    if (r != FR_OK)
        return r;
    if (!is_dir)
        return FR_NO_PATH;
    bool write = mode & 2;
    uint8_t disp = (mode >> 2) & 3;
    r = find_child(dir, p.back(), hp, is_dir);
    bool exists = r == FR_OK;
    if (r != FR_OK && r != FR_NO_FILE)
        return r;
    if (!exists && disp == 0)
        return FR_NO_FILE;
    if (exists && disp == 1)
        return FR_EXIST;

    OpenHow how = OPEN_READ;
    if (exists)
    {
        if (is_dir)
            return FR_DENIED;
        int readers, writers;
        lock_state(lock_key(hp), readers, writers);
        if (writers || (write && readers))
            return FR_LOCKED;
        if (write && (host_attr(hp, false) & AM_RDO))
            return FR_DENIED;
        if (write)
            how = disp == 2 ? OPEN_RW_TRUNC : OPEN_RW;
    }
    else
    {
        hp = dir / path_from_utf8(p.back());
        how = OPEN_RW_NEW;
    }

    int fd;
    if ((r = os_open(hp, how, fd)) != FR_OK)
        return r;
    uint64_t sz;
    if (!os_size(fd, sz))
    {
        os_close(fd);
        return FR_DISK_ERR;
    }
    Handle &h = handles[id];
    h = Handle();
    h.kind = K_FILE;
    h.mode = mode;
    h.fd = fd;
    h.size = (uint32_t)std::min<uint64_t>(sz, 0xFFFFFFFFu);
    h.written = !exists || disp == 2;
    h.key = lock_key(hp);
    size = h.size;
    if (write)
        count_used();
    return FR_OK;
}

int Fs::open_dir(uint8_t id, const Path &p)
{
    fs::path hp;
    bool is_dir;
    int r = resolve(p, p.size(), hp, is_dir);
    if (r == FR_NO_FILE)
        r = FR_NO_PATH;
    if (r != FR_OK)
        return r;
    if (!is_dir)
        return FR_NO_PATH;
    Handle &h = handles[id];
    h = Handle();
    std::error_code ec;
    for (fs::directory_iterator it(hp, ec), end; !ec && it != end; it.increment(ec))
    {
        std::string name = path_to_utf8(it->path().filename());
        Entry e;
        if (valid_name(name) && entry_for(it->path(), name, e))
            h.list.push_back(e);
    }
    if (ec)
    {
        h = Handle();
        return map_error(ec);
    }
    h.kind = K_DIR;
    h.mode = 1;
    h.key = lock_key(hp);
    return FR_OK;
}

int Fs::close(uint8_t id)
{
    Handle &h = handles[id];
    int r = FR_OK;
    if (h.fd >= 0)
    {
        r = os_close(h.fd);
        if (h.written && r == FR_OK)
        {
            // FatFs sets the modification time when it closes a written file
            std::error_code ec;
            fs::last_write_time(path_from_utf8(h.key), fs::file_time_type::clock::now(), ec);
        }
    }
    h = Handle();
    return r;
}

void Fs::close_all()
{
    for (uint8_t id = 0; id < MAX_HANDLES; id++)
        if (handles[id].kind != K_NONE)
            close(id);
}

int Fs::read(uint8_t id, uint32_t offset, uint8_t *buf, uint32_t n, uint32_t &got)
{
    Handle &h = handles[id];
    got = 0;
    if (offset >= h.size)
        return FR_OK;
    n = std::min<uint32_t>(n, h.size - offset);
    while (got < n)
    {
        long long k = os_pread(h.fd, buf + got, n - got, (uint64_t)offset + got);
        if (k < 0)
            return map_errno(errno);
        if (k == 0)
            break;
        got += (uint32_t)k;
    }
    return FR_OK;
}

int Fs::write(uint8_t id, uint32_t offset, const uint8_t *buf, uint32_t n, uint32_t &put)
{
    Handle &h = handles[id];
    put = 0;
    // the card's capacity: the file may grow into the free clusters only
    bool full = false;
    uint64_t end = (uint64_t)offset + n, have = clusters(h.size);
    if (capacity && end > h.size && clusters(end) - have > room())
    {
        count_used(); // files may have been removed since
        if (clusters(end) - have > room())
        {
            uint64_t limit = (have + room()) * CLUSTER_BYTES;
            n = limit > offset ? (uint32_t)std::min<uint64_t>(n, limit - offset) : 0;
            full = true;
        }
    }
    int r = full ? RES_DISK_FULL : FR_OK;
    while (put < n)
    {
        long long k = os_pwrite(h.fd, buf + put, n - put, (uint64_t)offset + put);
        if (k <= 0)
        {
            r = k < 0 ? map_errno(errno) : RES_DISK_FULL;
            break;
        }
        put += (uint32_t)k;
    }
    if (put)
        h.written = true;
    uint32_t size = std::max<uint32_t>(h.size, offset + put);
    used += clusters(size) - have;
    h.size = size;
    return r;
}

int Fs::flush(uint8_t id)
{
    return os_sync(handles[id].fd);
}

int Fs::truncate(uint8_t id, uint32_t size)
{
    Handle &h = handles[id];
    int r = os_truncate(h.fd, size);
    if (r == FR_OK)
    {
        uint64_t freed = clusters(h.size) - clusters(size);
        used = used > freed ? used - freed : 0;
        h.size = size;
        h.written = true;
    }
    return r;
}

bool Fs::dir_peek(uint8_t id, const Entry *&e) const
{
    const Handle &h = handles[id];
    if (h.next >= h.list.size())
        return false;
    e = &h.list[h.next];
    return true;
}

} // namespace sandbox_fs
