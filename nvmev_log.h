/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef _NVMEV_LOG_H
#define _NVMEV_LOG_H

#include <linux/kernel.h>
#include <linux/printk.h>

/*
 * Standalone logging interface; including this header does not change the
 * existing NVMEV_INFO/ERROR/DEBUG macros in nvmev.h.
 *
 * Integration, in exactly ONE .c file linked into the module (currently ssd.c):
 *
 *     #define NVMEV_LOG_IMPLEMENTATION
 *     #include "nvmev_log.h"
 *
 * In other .c files, include this header normally (use ../nvmev_log.h from
 * a direct subdirectory). No Kbuild entry or init/exit hook is needed.
 * The implementation define must precede the FIRST inclusion in that .c file.
 *
 * Example calls, each returning 0 on success or a negative errno:
 *
 *     ret = NVMEV_LOG_FILE("/var/log/nvmevirt/io.txt",
 *                          "sqid=%d cid=%u", sqid, cid);
 *     ret = NVMEV_LOG_FILE("/var/log/nvmevirt/gc.txt", "line=%d", line);
 *     ret = NVMEV_LOG_FILE_RESET("/var/log/nvmevirt/io.txt", "new run");
 *     ret = nvmev_log_file_clear("/var/log/nvmevirt/gc.txt");
 *
 * File output contract:
 * - The path must be absolute, and its parent directory must already exist.
 *   Resolution and access checks use the calling task's filesystem context
 *   and credentials. Missing regular files are created with mode 0644,
 *   subject to the calling task's umask.
 * - NVMEV_LOG_FILE appends; NVMEV_LOG_FILE_RESET truncates existing contents
 *   before writing. Formatting is validated before either file is opened.
 *   Truncation and writing share the same mutex as append calls.
 * - nvmev_log_file_clear creates or truncates a file without writing a line.
 * - Each formatted call synchronously opens, writes one line, and closes the file.
 *   Trailing CR/LF characters are replaced with exactly one LF. Embedded
 *   CR, LF or NUL characters are rejected, as are oversized messages.
 * - nvmev_log_file_append writes a caller-formatted block as-is in one open.
 * - Calls through this implementation share one mutex, even across .c files
 *   and different paths. External writers do not share this mutex.
 * - Only call from sleepable process context, with no spinlocks held.
 *   Do not call from interrupt/atomic context or a filesystem reclaim path.
 * - Store logs on a filesystem independent of the emulated NVMeVirt device;
 *   writing to that device can recursively re-enter NVMeVirt and deadlock.
 * - Successful writes reach the filesystem cache; no fsync is performed.
 *   An I/O error can leave a partial line in the file, so check the return
 *   value. There is no automatic fallback to printk or retry after return.
 *
 * This simple synchronous interface is intended for low-volume diagnostics,
 * not per-I/O performance measurements: allocation and file I/O add latency.
 */

/* Includes the final LF; formatted input must be shorter than this limit. */
#define NVMEV_LOG_LINE_MAX 4096

int nvmev_log_file(const char *path, const char *fmt, ...) __printf(2, 3);
int nvmev_log_file_reset(const char *path, const char *fmt, ...) __printf(2, 3);
int nvmev_log_file_clear(const char *path);
int nvmev_log_file_append(const char *path, const char *buf, size_t len);

#define NVMEV_LOG_FILE(path, fmt, ...) \
	nvmev_log_file((path), (fmt), ##__VA_ARGS__)
#define NVMEV_LOG_FILE_RESET(path, fmt, ...) \
	nvmev_log_file_reset((path), (fmt), ##__VA_ARGS__)

/* Optional console interfaces for future callers; existing macros stay intact. */
#define NVMEV_LOG_INFO(fmt, ...) \
	printk(KERN_INFO "NVMeVirt: " fmt, ##__VA_ARGS__)
#define NVMEV_LOG_ERROR(fmt, ...) \
	printk(KERN_ERR "NVMeVirt: " fmt, ##__VA_ARGS__)
#define NVMEV_LOG_DEBUG(fmt, ...) \
	pr_debug("NVMeVirt: " fmt, ##__VA_ARGS__)

#ifdef NVMEV_LOG_IMPLEMENTATION

#include <linux/err.h>
#include <linux/errno.h>
#include <linux/fcntl.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/preempt.h>
#include <linux/slab.h>
#include <linux/stat.h>
#include <linux/string.h>

static DEFINE_MUTEX(nvmev_log_file_lock);

int nvmev_log_file_clear(const char *path)
{
	struct file *file;
	int ret, close_ret;

	if (!path || path[0] != '/')
		return -EINVAL;
	if (in_interrupt() || irqs_disabled() || in_atomic())
		return -EWOULDBLOCK;

	might_sleep();
	mutex_lock(&nvmev_log_file_lock);
	file = filp_open(path, O_WRONLY | O_CREAT | O_TRUNC | O_NONBLOCK, 0644);
	if (IS_ERR(file)) {
		ret = PTR_ERR(file);
		goto out_unlock;
	}
	ret = S_ISREG(file_inode(file)->i_mode) ? 0 : -EINVAL;
	close_ret = filp_close(file, NULL);
	if (!ret)
		ret = close_ret;
out_unlock:
	mutex_unlock(&nvmev_log_file_lock);
	return ret;
}

static int nvmev_log_write(const char *path, bool reset, const char *buf, size_t len)
{
	struct file *file;
	loff_t pos = 0;
	size_t done = 0;
	ssize_t written;
	int ret, close_ret;
	int flags = O_WRONLY | O_CREAT | O_NONBLOCK;

	mutex_lock(&nvmev_log_file_lock);
	/* O_NONBLOCK avoids waiting on a FIFO before the regular-file check. */
	flags |= reset ? O_TRUNC : O_APPEND;
	file = filp_open(path, flags, 0644);
	if (IS_ERR(file)) {
		ret = PTR_ERR(file);
		goto out_unlock;
	}

	if (!S_ISREG(file_inode(file)->i_mode)) {
		ret = -EINVAL;
		goto out_close;
	}

	ret = 0;
	while (done < len) {
		written = kernel_write(file, buf + done, len - done, &pos);
		if (written <= 0) {
			ret = written < 0 ? (int)written : -EIO;
			break;
		}
		done += written;
	}

out_close:
	close_ret = filp_close(file, NULL);
	if (!ret)
		ret = close_ret;
out_unlock:
	mutex_unlock(&nvmev_log_file_lock);
	return ret;
}

int nvmev_log_file_append(const char *path, const char *buf, size_t len)
{
	if (!path || path[0] != '/' || !buf || !len)
		return -EINVAL;
	if (in_interrupt() || irqs_disabled() || in_atomic())
		return -EWOULDBLOCK;

	might_sleep();
	return nvmev_log_write(path, false, buf, len);
}

static int __printf(3, 0) nvmev_log_vfile(const char *path, bool reset,
					const char *fmt, va_list args)
{
	char *line;
	int len, ret;

	if (!path || path[0] != '/' || !fmt)
		return -EINVAL;

	/* Reject common non-sleepable contexts before allocating or taking locks. */
	if (in_interrupt() || irqs_disabled() || in_atomic())
		return -EWOULDBLOCK;

	might_sleep();
	line = kmalloc(NVMEV_LOG_LINE_MAX, GFP_KERNEL);
	if (!line)
		return -ENOMEM;

	len = vsnprintf(line, NVMEV_LOG_LINE_MAX, fmt, args);

	/* Never silently truncate a result. Leave room for the final LF. */
	if (len < 0 || len >= NVMEV_LOG_LINE_MAX) {
		ret = -EMSGSIZE;
		goto out_free;
	}

	while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r'))
		len--;

	if (memchr(line, '\n', len) || memchr(line, '\r', len) ||
	    memchr(line, '\0', len)) {
		ret = -EINVAL;
		goto out_free;
	}
	line[len++] = '\n';
	ret = nvmev_log_write(path, reset, line, len);
out_free:
	kfree(line);
	return ret;
}

int nvmev_log_file(const char *path, const char *fmt, ...)
{
	va_list args;
	int ret;

	va_start(args, fmt);
	ret = nvmev_log_vfile(path, false, fmt, args);
	va_end(args);
	return ret;
}

int nvmev_log_file_reset(const char *path, const char *fmt, ...)
{
	va_list args;
	int ret;

	va_start(args, fmt);
	ret = nvmev_log_vfile(path, true, fmt, args);
	va_end(args);
	return ret;
}

#endif /* NVMEV_LOG_IMPLEMENTATION */

#endif /* _NVMEV_LOG_H */
