/*
 * HID over UART protocol implementation
 *
 * Copyright (c) 2025 Egahp
 *
 * Copyright (c) 2012 Benjamin Tissoires <benjamin.tissoires@gmail.com>
 * Copyright (c) 2012 Ecole Nationale de l'Aviation Civile, France
 * Copyright (c) 2012 Red Hat, Inc
 *
 * This code is partly based on "USB HID support for Linux":
 *
 *  Copyright (c) 1999 Andreas Gal
 *  Copyright (c) 2000-2005 Vojtech Pavlik <vojtech@suse.cz>
 *  Copyright (c) 2005 Michael Haboustak <mike-@cinci.rr.com> for Concept2, Inc
 *  Copyright (c) 2007-2008 Oliver Neukum
 *  Copyright (c) 2006-2010 Jiri Kosina
 *
 * This file is subject to the terms and conditions of the GNU General Public
 * License.  See the file COPYING in the main directory of this archive for
 * more details.
 */

#include <linux/module.h>
#include <linux/serdev.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/irq.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/pm.h>
#include <linux/device.h>
#include <linux/completion.h>
#include <linux/err.h>
#include <linux/string.h>
#include <linux/list.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/hid.h>
#include <linux/mutex.h>
#include <linux/kfifo.h>
#include <asm/unaligned.h>

#include "../hid-ids.h"
#include "uart-hid.h"

/* Magic Header*/
#define UART_HID_MAGIC_INREP  0x50455249 /* 'I' 'R' 'E' 'P' */
#define UART_HID_MAGIC_OUTREP 0x5045524F /* 'O' 'R' 'E' 'P' */
#define UART_HID_MAGIC_INDAT  0x54414449 /* 'I' 'D' 'A' 'T' */
#define UART_HID_MAGIC_OUTDAT 0x5441444F /* 'O' 'D' 'A' 'T' */

/* Command opcodes */
#define UART_HID_OPCODE_RESET        0x01
#define UART_HID_OPCODE_GET_REPORT   0x02
#define UART_HID_OPCODE_SET_REPORT   0x03
#define UART_HID_OPCODE_GET_IDLE     0x04
#define UART_HID_OPCODE_SET_IDLE     0x05
#define UART_HID_OPCODE_GET_PROTOCOL 0x06
#define UART_HID_OPCODE_SET_PROTOCOL 0x07
#define UART_HID_OPCODE_SET_POWER    0x08
#define UART_HID_OPCODE_GET_WORK     0x09
#define UART_HID_OPCODE_SET_WORK     0x0A

/* Report Type */
#define UART_HID_RTYPE_INPUT   1
#define UART_HID_RTYPE_OUTPUT  2
#define UART_HID_RTYPE_FEATURE 3

/* flags */
#define UART_HID_WORKING    0

/* power state */
#define UART_HID_PWR_ON    0x00
#define UART_HID_PWR_SLEEP 0x01

/* work state */
#define UART_HID_WORK_START 0x00
#define UART_HID_WORK_STOP  0x01

#define UART_HID_TIMEOUT_AUTO 0x00000000

/* dMagic followed by wLength (or the first two descriptor bytes). */
#define UART_HID_HEADER_SIZE (sizeof(__le32) + sizeof(__le16))
#define UART_HID_RX_STALL_TIMEOUT_MS 500

/* debug option */
static bool debug = false;
module_param(debug, bool, 0644);
MODULE_PARM_DESC(debug, "Log UART HID setup and command transfers to the console");

#define uart_hid_dbg(uhid, fmt, arg...)                    \
    do {                                                   \
        if (READ_ONCE(debug))                              \
            dev_info(&(uhid)->serdev->dev, fmt, ##arg);     \
    } while (0)

struct uart_hid_desc {
    __le16 wHIDDescRegister;
    __le16 wHIDDescLength;
    __le16 bcdVersion;
    __le16 wReportDescLength;
    __le16 wReportDescRegister;
    __le16 wInputRegister;
    __le16 wMaxInputLength;
    __le16 wOutputRegister;
    __le16 wMaxOutputLength;
    __le16 wCommandRegister;
    __le16 wDataRegister;
    __le16 wVendorID;
    __le16 wProductID;
    __le16 wVersionID;
    __le32 reserved;
} __packed;

/* Keep counters per DT endpoint across unbind/probe, not per transient HID
 * number. The driver holds a module reference for every active binding. */
struct uart_hid_stats {
    struct list_head link;
    char *path;
    atomic64_t errors, timeouts, enumerations;
};

static LIST_HEAD(uart_hid_ports);
static DEFINE_MUTEX(uart_hid_ports_lock);

static struct uart_hid_stats *uart_hid_port_stats(struct device *dev)
{
    struct uart_hid_stats *stats;
    char *path = dev->of_node ? kasprintf(GFP_KERNEL, "%pOF", dev->of_node) :
                               kstrdup(dev_name(dev), GFP_KERNEL);

    if (!path)
        return NULL;
    mutex_lock(&uart_hid_ports_lock);
    list_for_each_entry(stats, &uart_hid_ports, link)
        if (!strcmp(stats->path, path))
            goto out;
    stats = kzalloc(sizeof(*stats), GFP_KERNEL);
    if (stats) {
        stats->path = path;
        path = NULL;
        list_add(&stats->link, &uart_hid_ports);
    }
out:
    mutex_unlock(&uart_hid_ports_lock);
    kfree(path);
    return stats;
}

static void __exit uart_hid_release_stats(void)
{
    struct uart_hid_stats *stats, *next;

    list_for_each_entry_safe(stats, next, &uart_hid_ports, link) {
        list_del(&stats->link);
        kfree(stats->path);
        kfree(stats);
    }
}
module_exit(uart_hid_release_stats);

/* The main device structure */
struct uart_hid {
    struct serdev_device *serdev; /* serial device */
    struct hid_device    *hid;    /* pointer to corresponding HID dev */
    struct uart_hid_desc  hdesc;  /* the HID Descriptor */
    struct uart_hid_stats *stats;
    bool desynced; /* one error per run of discarded bytes, under rx_lock */

    size_t irepsize; /* input report buffer size */
    size_t idatsize; /* input data buffer size */
    size_t odatsize; /* output data/report buffer size */
    size_t irawsize; /* input raw buffer size */

    u8 *irepbuf; /* input report buffer */
    u8 *idatbuf; /* input data buffer */
    u8 *odatbuf; /* output data/report buffer */
    u8 *irawbuf; /* input raw buffer */

    /* Protect the stream and pending reply against timeout and resize. */
    struct mutex rx_lock;
    struct kfifo rxfifo;
    unsigned long last_rx;
    struct completion reply;
    u8 *recvbuf; /* caller's buffer, NULL when no reply is pending */
    u16 recvsize;
    u16 wantsize;
    unsigned int rx_bytes;
    unsigned int rx_chunks;
    u8 rx_head[UART_HID_HEADER_SIZE];

    unsigned long flags;    /* device flags */
    unsigned long quirks;   /* Various quirks */
    u32           baudrate; /* current baudrate */

    struct mutex        reset_lock;
    struct uarthid_ops *ops;
};

static ssize_t errors_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct uart_hid *uhid = dev_get_drvdata(dev);

    return sysfs_emit(buf, "%lld\n", atomic64_read(&uhid->stats->errors));
}
static DEVICE_ATTR_RO(errors);

static ssize_t timeouts_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct uart_hid *uhid = dev_get_drvdata(dev);

    return sysfs_emit(buf, "%lld\n", atomic64_read(&uhid->stats->timeouts));
}
static DEVICE_ATTR_RO(timeouts);

static ssize_t reenumerations_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct uart_hid *uhid = dev_get_drvdata(dev);

    return sysfs_emit(buf, "%lld\n", atomic64_read(&uhid->stats->enumerations) - 1);
}
static DEVICE_ATTR_RO(reenumerations);

static ssize_t hid_version_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct uart_hid *uhid = dev_get_drvdata(dev);

    return sysfs_emit(buf, "0x%04x\n", le16_to_cpu(uhid->hdesc.bcdVersion));
}
static DEVICE_ATTR_RO(hid_version);

/* Count the report ID, but not the UART envelope or its length word. */
static ssize_t input_max_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct uart_hid *uhid = dev_get_drvdata(dev);
    u16 len = le16_to_cpu(uhid->hdesc.wMaxInputLength);

    return sysfs_emit(buf, "%u\n", len > 2 ? len - 2 : 0);
}
static DEVICE_ATTR_RO(input_max);

static ssize_t output_max_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct uart_hid *uhid = dev_get_drvdata(dev);
    u16 len = le16_to_cpu(uhid->hdesc.wMaxOutputLength);

    return sysfs_emit(buf, "%u\n", len > 2 ? len - 2 : 0);
}
static DEVICE_ATTR_RO(output_max);

static struct attribute *uart_hid_attrs[] = {
    &dev_attr_errors.attr, &dev_attr_timeouts.attr, &dev_attr_reenumerations.attr,
    &dev_attr_hid_version.attr, &dev_attr_input_max.attr, &dev_attr_output_max.attr,
    NULL,
};

static const struct attribute_group uart_hid_group = {
    .name = "uart_hid",
    .attrs = uart_hid_attrs,
};

static const struct uart_hid_quirks {
    __u16 idVendor;
    __u16 idProduct;
    __u32 quirks;
} uart_hid_quirks[] = {
    { 0, 0 },
};

/**
 * uart_hid_lookup_quirk: return any quirks associated with a UART HID device
 * @idVendor: the 16-bit vendor ID
 * @idProduct: the 16-bit product ID
 *
 * Returns: a u32 quirks value.
 */
static u32 uart_hid_lookup_quirk(const u16 idVendor, const u16 idProduct)
{
    u32 quirks = 0;
    int n;

    for (n = 0; uart_hid_quirks[n].idVendor; n++)
        if (uart_hid_quirks[n].idVendor == idVendor &&
            (uart_hid_quirks[n].idProduct == (__u16)HID_ANY_ID ||
             uart_hid_quirks[n].idProduct == idProduct))
            quirks = uart_hid_quirks[n].quirks;

    return quirks;
}

/**
 *  uart_hid_xfer - Transfer data to/from a UART HID device
 * @uhid: the uart hid device
 * @send_buf: buffer containing data to send
 * @send_len: length of data to send
 * @recv_buf: buffer to store received data
 * @recv_len: length of data to receive
 * @timeout: operation timeout, 0: auto, other: timeout in ms
 */
static int uart_hid_xfer(struct uart_hid *uhid,
                         u8 *send_buf, int send_len,
                         u8 *recv_buf, int recv_len, u32 timeout)
{
    struct serdev_device *serdev = uhid->serdev;
    u32                   timeout_actual = timeout;
    int                   ret;

    /* Arm the reply before writing: RX may run before write returns. */
    if (recv_len) {
        mutex_lock(&uhid->rx_lock);
        if (recv_len < UART_HID_HEADER_SIZE || recv_len > kfifo_size(&uhid->rxfifo)) {
            mutex_unlock(&uhid->rx_lock);
            return -EINVAL;
        }
        /* Discard stale probe traffic, but not a live split input report. */
        if (!test_bit(UART_HID_WORKING, &uhid->flags)) {
            kfifo_reset(&uhid->rxfifo);
            uhid->desynced = false;
        }
        reinit_completion(&uhid->reply);
        uhid->recvbuf = recv_buf;
        uhid->wantsize = recv_len;
        uhid->rx_bytes = 0;
        uhid->rx_chunks = 0;
        mutex_unlock(&uhid->rx_lock);
    }

    uart_hid_dbg(uhid, "TX %d bytes: %*ph, expected RX=%d\n",
                 send_len, min(send_len, 8), send_buf, recv_len);
    ret = serdev_device_write(serdev, send_buf, send_len, MAX_SCHEDULE_TIMEOUT);
    if (ret != send_len) {
        if (ret == -ETIMEDOUT)
            atomic64_inc(&uhid->stats->timeouts);
        else
            atomic64_inc(&uhid->stats->errors);
        dev_err(&serdev->dev, "UART write failed: %d/%d\n", ret, send_len);
        ret = ret < 0 ? ret : -EIO;
        if (recv_len)
            goto cancel;
        return ret;
    }

    if (!recv_len)
        return 0;

    if (timeout == UART_HID_TIMEOUT_AUTO) {
        u32 xfer_time = recv_len * 10 * 1000 / uhid->baudrate;
        timeout_actual = xfer_time < 25 ? 50 : 50 + xfer_time;
    }

    if (!wait_for_completion_timeout(&uhid->reply, msecs_to_jiffies(timeout_actual))) {
        atomic64_inc(&uhid->stats->timeouts);
        ret = -ETIMEDOUT;
        goto cancel;
    }

    /* Log once per reply, not per fragment or keyboard input report. */
    uart_hid_dbg(uhid, "RX IDAT %u/%d bytes, chunks=%u rx=%u first=%*ph\n",
                 uhid->recvsize, recv_len, uhid->rx_chunks, uhid->rx_bytes,
                 (int)sizeof(uhid->rx_head), uhid->rx_head);

    /* A short IDAT with a zero length means "not implemented". */
    return uhid->recvsize == recv_len ? 0 : -ENOSYS;

cancel:
    mutex_lock(&uhid->rx_lock);
    if (ret == -ETIMEDOUT)
        dev_err(&serdev->dev,
                "reply timeout %u ms: tx=%*ph expected=%d rx=%u chunks=%u buffered=%u first=%*ph\n",
                timeout_actual, min(send_len, 8), send_buf, recv_len,
                uhid->rx_bytes, uhid->rx_chunks, kfifo_len(&uhid->rxfifo),
                min_t(unsigned int, uhid->rx_bytes, sizeof(uhid->rx_head)),
                uhid->rx_head);
    uhid->recvbuf = NULL;
    /* Never splice a timed-out partial reply into the next transfer. */
    kfifo_reset(&uhid->rxfifo);
    uhid->desynced = false;
    mutex_unlock(&uhid->rx_lock);
    return ret;
}

static int uart_hid_fetch_reg(struct uart_hid *uhid, __le16 reg,
                              void *buf, size_t len)
{
    int    ret;
    size_t odatlen = 0;
    size_t irawlen = len + sizeof(__le32);

    if (irawlen > uhid->irawsize)
        return -EINVAL;

    /* dMagic */
    *(__le32 *)(uhid->odatbuf + odatlen) = cpu_to_le32(UART_HID_MAGIC_OUTDAT);
    odatlen += sizeof(__le32);

    /* wReg */
    *(__le16 *)(uhid->odatbuf + odatlen) = reg;
    odatlen += sizeof(__le16);

    ret = uart_hid_xfer(uhid, uhid->odatbuf, odatlen,
                        uhid->irawbuf, irawlen, UART_HID_TIMEOUT_AUTO);
    if (ret) {
        dev_err(&uhid->serdev->dev,
                "failed to fetch reg from device: %d\n", ret);
        return ret;
    }

    /* remove dMagic */
    memcpy(buf, (uhid->irawbuf + sizeof(__le32)), len);
    return 0;
}

static size_t uart_hid_encode_command(u8 *buf, u8 opcode,
                                      int report_type, int report_id)
{
    size_t length = 0;

    if (report_id < 0x0F) {
        buf[length++] = report_type << 4 | report_id;
        buf[length++] = opcode;
    } else {
        buf[length++] = report_type << 4 | 0x0F;
        buf[length++] = opcode;
        buf[length++] = report_id;
    }

    return length;
}

static int uart_hid_get_report(struct uart_hid *uhid,
                               u8 report_type, u8 report_id, u8 *recv_buf, size_t recv_len)
{
    int    ret;
    size_t odatlen = 0;
    size_t idatlen = sizeof(__le32) + sizeof(__le16) + recv_len;
    size_t ret_count;

    if (idatlen > uhid->idatsize)
        return -EINVAL;

    uart_hid_dbg(uhid, "%s\n", __func__);

    /* dMagic */
    *(__le32 *)(uhid->odatbuf + odatlen) = cpu_to_le32(UART_HID_MAGIC_OUTDAT);
    odatlen += sizeof(__le32);

    /* wReg */
    *(__le16 *)(uhid->odatbuf + odatlen) = uhid->hdesc.wCommandRegister;
    odatlen += sizeof(__le16);

    /* wCommand + [bReportId] */
    odatlen += uart_hid_encode_command(uhid->odatbuf + odatlen,
                                       UART_HID_OPCODE_GET_REPORT,
                                       report_type, report_id);

    /* wReg */
    put_unaligned_le16(le16_to_cpu(uhid->hdesc.wDataRegister),
                       uhid->odatbuf + odatlen);
    odatlen += sizeof(__le16);

    ret = uart_hid_xfer(uhid, uhid->odatbuf, odatlen, uhid->idatbuf,
                        idatlen, UART_HID_TIMEOUT_AUTO);
    if (ret) {
        dev_err(&uhid->serdev->dev,
                "failed to get report from device: %d\n", ret);
        return ret;
    }

    /* wLength */
    ret_count = le16_to_cpup((__le16 *)(uhid->idatbuf + sizeof(__le32)));
    if (ret_count != (sizeof(__le16) + recv_len)) {
        atomic64_inc(&uhid->stats->errors);
        return -EIO;
    }

    /* remove dMagic + wLength */
    memcpy(recv_buf, uhid->idatbuf + sizeof(__le32) + sizeof(__le16), recv_len);

    if (report_id && recv_len && recv_buf[0] != report_id) {
        atomic64_inc(&uhid->stats->errors);
        dev_err(&uhid->serdev->dev,
                "device returned incorrect report (%d vs %d expected)\n",
                recv_buf[0], report_id);
        return -EINVAL;
    }

    return recv_len;
}

static size_t uart_hid_format_report(u8 *buf, const u8 *data,
                                     size_t size)
{
    size_t length = sizeof(__le16); /* reserve space to store size */

    memcpy(buf + length, data, size);
    length += size;

    /* Store overall size in the beginning of the buffer */
    put_unaligned_le16(length, buf);

    return length;
}

/**
 * uart_hid_set_or_output_report: forward an incoming report to the device
 * @uhid: the uart hid device
 * @report_type: 0x03 for HID_FEATURE_REPORT ; 0x02 for HID_OUTPUT_REPORT
 * @report_id: the report ID
 * @buf: the actual data to transfer, without the report ID
 * @data_len: size of buf
 * @do_set: true: use SET_REPORT HID command, false: send plain OUTPUT report
 */
static int uart_hid_set_or_output_report(struct uart_hid *uhid, u8 report_type,
                                         u8 report_id, const u8 *buf,
                                         size_t data_len, bool do_set)
{
    int    ret;
    size_t odatlen = sizeof(__le32) + /* dMagic */
                     sizeof(__le16) + /* wReg */
                     sizeof(__le16) + /* wCommand */
                     sizeof(u8) +     /* bReportId */
                     sizeof(__le16) + /* wReg */
                     sizeof(__le16) + /* wLength */
                     data_len;

    uart_hid_dbg(uhid, "uart_hid_%s_report\n", do_set ? "set" : "output");

    if (odatlen > uhid->odatsize)
        return -EINVAL;

    /* output report is disabled when wMaxOutputLength equal 0 */
    if (!do_set && (le16_to_cpu(uhid->hdesc.wMaxOutputLength) == 0))
        return -ENOSYS;

    if (!do_set && ((data_len + sizeof(__le16)) >
                    le16_to_cpu(uhid->hdesc.wMaxOutputLength)))
        return -EINVAL;

    odatlen = 0;

    if (do_set) {
        /* dMagic */
        *(__le32 *)(uhid->odatbuf + odatlen) = cpu_to_le32(UART_HID_MAGIC_OUTDAT);
        odatlen += sizeof(__le32);

        /* wReg */
        *(__le16 *)(uhid->odatbuf + odatlen) = uhid->hdesc.wCommandRegister;
        odatlen += sizeof(__le16);

        /* wCommand + [bReportId] */
        odatlen += uart_hid_encode_command(uhid->odatbuf + odatlen,
                                           UART_HID_OPCODE_SET_REPORT,
                                           report_type, report_id);

        /* wReg */
        put_unaligned_le16(le16_to_cpu(uhid->hdesc.wDataRegister),
                           uhid->odatbuf + odatlen);
        odatlen += sizeof(__le16);
    } else {
        /* dMagic */
        *(__le32 *)(uhid->odatbuf + odatlen) = cpu_to_le32(UART_HID_MAGIC_OUTREP);
        odatlen += sizeof(__le32);

        /* wReg */
        *(__le16 *)(uhid->odatbuf + odatlen) = uhid->hdesc.wOutputRegister;
        odatlen += sizeof(__le16);
    }

    odatlen += uart_hid_format_report(uhid->odatbuf + odatlen, buf, data_len);

    ret = uart_hid_xfer(uhid, uhid->odatbuf, odatlen, NULL, 0, UART_HID_TIMEOUT_AUTO);
    if (ret) {
        dev_err(&uhid->serdev->dev,
                "failed to %s report to device: %d\n", do_set ? "set" : "output", ret);
        return ret;
    }

    return data_len;
}

static int uart_hid_set_power_command(struct uart_hid *uhid, int power_state)
{
    size_t odatlen = 0;

    /* dMagic */
    *(__le32 *)(uhid->odatbuf + odatlen) = cpu_to_le32(UART_HID_MAGIC_OUTDAT);
    odatlen += sizeof(__le32);

    /* wReg */
    *(__le16 *)(uhid->odatbuf + odatlen) = uhid->hdesc.wCommandRegister;
    odatlen += sizeof(__le16);

    /* wCommand + [bReportId] */
    odatlen += uart_hid_encode_command(uhid->odatbuf + odatlen,
                                       UART_HID_OPCODE_SET_POWER,
                                       0, power_state);

    return uart_hid_xfer(uhid, uhid->odatbuf, odatlen, NULL, 0, UART_HID_TIMEOUT_AUTO);
}

static int uart_hid_set_power(struct uart_hid *uhid, int power_state)
{
    int ret;

    uart_hid_dbg(uhid, "%s: %s\n", __func__,
                 power_state == UART_HID_PWR_ON ? "power on" : "power sleep");

    ret = uart_hid_set_power_command(uhid, power_state);
    if (ret)
        dev_err(&uhid->serdev->dev,
                "failed to change power setting.\n");

    /*
     * The HID over UART specification states that if a DEVICE needs time
     * after the PWR_ON request, it should utilise CLOCK stretching.
     * However, it has been observered that the Windows driver provides a
     * 1ms sleep between the PWR_ON and RESET requests.
     * According to Goodix Windows even waits 60 ms after (other?)
     * PWR_ON requests. Testing has confirmed that several devices
     * will not work properly without a delay after a PWR_ON request.
     */
    if (!ret && power_state == UART_HID_PWR_ON)
        msleep(60);

    return ret;
}

static size_t uart_hid_format_work(u8 *buf, u32 baudrate)
{
    size_t length = sizeof(__le16); /* reserve space to store size */

    /* store 4byte baudrate */
    put_unaligned_le32(cpu_to_le32(baudrate), buf + length);
    length += sizeof(__le32);

    /* Store overall size in the beginning of the buffer */
    put_unaligned_le16(length, buf);

    return length;
}

static int uart_hid_set_work_command(struct uart_hid *uhid, int work_state,
                                     u32 baudrate)
{
    size_t odatlen = 0;

    /* dMagic */
    *(__le32 *)(uhid->odatbuf + odatlen) = cpu_to_le32(UART_HID_MAGIC_OUTDAT);
    odatlen += sizeof(__le32);

    /* wReg */
    *(__le16 *)(uhid->odatbuf + odatlen) = uhid->hdesc.wCommandRegister;
    odatlen += sizeof(__le16);

    /* wCommand + [bReportId] */
    odatlen += uart_hid_encode_command(uhid->odatbuf + odatlen,
                                       UART_HID_OPCODE_SET_WORK,
                                       0, work_state);

    /* wReg */
    put_unaligned_le16(le16_to_cpu(uhid->hdesc.wDataRegister),
                       uhid->odatbuf + odatlen);
    odatlen += sizeof(__le16);

    odatlen += uart_hid_format_work(uhid->odatbuf + odatlen, baudrate);

    return uart_hid_xfer(uhid, uhid->odatbuf, odatlen, NULL, 0, UART_HID_TIMEOUT_AUTO);
}

static int uart_hid_set_work(struct uart_hid *uhid, int work_state)
{
    int ret;

    uart_hid_dbg(uhid, "%s: %s %u\n", __func__,
                 work_state == UART_HID_WORK_START ? "start" : "stop", uhid->baudrate);

    mutex_lock(&uhid->reset_lock);

    ret = uart_hid_set_work_command(uhid, work_state, uhid->baudrate);
    if (ret) {
        dev_err(&uhid->serdev->dev, "failed to set_work.\n");
        goto out_unlock;
    }

    ret = serdev_device_set_baudrate(uhid->serdev, uhid->baudrate);
    if (ret != uhid->baudrate) {
        dev_err(&uhid->serdev->dev, "failed to set baudrate %u\n", uhid->baudrate);
        goto out_unlock;
    }

out_unlock:
    mutex_unlock(&uhid->reset_lock);
    return ret;
}

static int uart_hid_execute_reset(struct uart_hid *uhid)
{
    int    ret;
    size_t odatlen = 0;
    size_t irawlen = sizeof(__le32) + sizeof(__le16);

    uart_hid_dbg(uhid, "resetting...\n");

    /* dMagic */
    *(__le32 *)(uhid->odatbuf + odatlen) = cpu_to_le32(UART_HID_MAGIC_OUTDAT);
    odatlen += sizeof(__le32);

    /* wReg */
    *(__le16 *)(uhid->odatbuf + odatlen) = uhid->hdesc.wCommandRegister;
    odatlen += sizeof(__le16);

    /* wCommand + [bReportId] */
    odatlen += uart_hid_encode_command(uhid->odatbuf + odatlen,
                                       UART_HID_OPCODE_RESET,
                                       0, 0);

    ret = uart_hid_xfer(uhid, uhid->odatbuf, odatlen, uhid->irawbuf, irawlen, 3000);
    if (ret || (le16_to_cpup((__le16 *)(uhid->irawbuf + sizeof(__le32))) != 0x0000)) {
        if (!ret)
            atomic64_inc(&uhid->stats->errors);
        dev_err(&uhid->serdev->dev, "failed to reset device.\n");
        ret = ret < 0 ? ret : -EIO;
    }

    return ret;
}

static int uart_hid_hwreset(struct uart_hid *uhid)
{
    int ret;

    uart_hid_dbg(uhid, "%s\n", __func__);

    /*
     * This prevents sending feature reports while the device is
     * being reset. Otherwise we may lose the reset complete
     * interrupt.
     */
    mutex_lock(&uhid->reset_lock);

    ret = uart_hid_set_power(uhid, UART_HID_PWR_ON);
    if (ret)
        goto out_unlock;

    ret = uart_hid_execute_reset(uhid);
    if (ret) {
        uart_hid_set_power(uhid, UART_HID_PWR_SLEEP);
        goto out_unlock;
    }

    ret = uart_hid_set_power(uhid, UART_HID_PWR_ON);
    if (ret)
        goto out_unlock;

    serdev_device_set_baudrate(uhid->serdev, uhid->baudrate);

out_unlock:
    mutex_unlock(&uhid->reset_lock);
    return ret;
}

/*
 * Consume one frame or one byte of noise. Leave incomplete frames in the
 * FIFO, including headers split across serdev callbacks. Called with rx_lock.
 */
static bool uart_hid_rx_packet(struct uart_hid *uhid)
{
    struct kfifo *fifo = &uhid->rxfifo;
    u8 header[UART_HID_HEADER_SIZE];
    u32 magic, size;
    u16 length;
    unsigned int n;

    n = kfifo_out_peek(fifo, header, sizeof(header));
    if (n < sizeof(__le32))
        return false;

    magic = get_unaligned_le32(header);
    if (magic != UART_HID_MAGIC_INREP &&
        (magic != UART_HID_MAGIC_INDAT || !uhid->recvbuf))
        goto desync;
    if (n < sizeof(header))
        return false;

    length = get_unaligned_le16(header + sizeof(__le32));

    if (magic == UART_HID_MAGIC_INDAT) {
        uhid->desynced = false;
        /*
         * Report descriptors start with raw HID bytes, not a length.
         * Only a zero word (reset or unsupported command) is a short ACK.
         */
        size = length ? uhid->wantsize : sizeof(header);
        if (kfifo_len(fifo) < size)
            return false;

        uhid->recvsize = kfifo_out(fifo, uhid->recvbuf, size);
        uhid->recvbuf = NULL;
        complete(&uhid->reply);
        return true;
    }

    /* IREP length includes the length word, but not the magic. */
    size = sizeof(__le32) + length;
    if (!length || length == sizeof(__le16)) {
        uhid->desynced = false;
        n = kfifo_out(fifo, header, sizeof(header));
        return n == sizeof(header);
    }
    if (length < sizeof(__le16) || size > uhid->irepsize) {
        dev_warn_ratelimited(&uhid->serdev->dev,
                             "invalid IREP length %u (buffer %zu)\n",
                             length, uhid->irepsize);
        goto desync;
    }
    uhid->desynced = false;
    if (kfifo_len(fifo) < size)
        return false;

    n = kfifo_out(fifo, uhid->irepbuf, size);
    if (n == size && test_bit(UART_HID_WORKING, &uhid->flags)) {
        if (uhid->hid->group != HID_GROUP_RMI)
            pm_wakeup_event(&uhid->serdev->dev, 0);

        if (hid_input_report(uhid->hid, HID_INPUT_REPORT,
                             uhid->irepbuf + sizeof(header),
                             size - sizeof(header), 1) < 0)
            atomic64_inc(&uhid->stats->errors);
    }
    return true;

desync:
    /* Invalid magic or unsolicited IDAT: scan for the next frame. */
    if (!uhid->desynced)
        atomic64_inc(&uhid->stats->errors);
    uhid->desynced = true;
    kfifo_skip(fifo);
    return true;
}

static int uart_hid_recv(struct serdev_device *serdev, const u8 *data,
                         size_t count)
{
    struct uart_hid *uhid = serdev_device_get_drvdata(serdev);
    struct kfifo *fifo = &uhid->rxfifo;
    size_t used = 0;

    mutex_lock(&uhid->rx_lock);
    if (!kfifo_initialized(fifo))
        goto out;

    if (!kfifo_is_empty(fifo) &&
        time_after(jiffies, uhid->last_rx +
                   msecs_to_jiffies(UART_HID_RX_STALL_TIMEOUT_MS))) {
        dev_warn_ratelimited(&serdev->dev, "discarding %u stalled RX bytes\n",
                             kfifo_len(fifo));
        if (!uhid->desynced)
            atomic64_inc(&uhid->stats->timeouts);
        uhid->desynced = false;
        kfifo_reset(fifo);
    }
    uhid->last_rx = jiffies;

    if (uhid->recvbuf) {
        if (uhid->rx_bytes < sizeof(uhid->rx_head))
            memcpy(uhid->rx_head + uhid->rx_bytes, data,
                   min(count, sizeof(uhid->rx_head) - uhid->rx_bytes));
        uhid->rx_bytes += count;
        uhid->rx_chunks++;
    }

    /* A chunk may contain the end of one frame and several more frames. */
    while (used < count) {
        used += kfifo_in(fifo, data + used, count - used);
        while (uart_hid_rx_packet(uhid))
            ;
    }
out:
    mutex_unlock(&uhid->rx_lock);
    return count;
}

/*
 * Traverse the supplied list of reports and find the longest
 */

static void uart_hid_find_max_report(struct hid_device *hid, unsigned int type,
                                     unsigned int *max)
{
    struct hid_report *report;
    unsigned int       size;

    /* We should not rely on wMaxInputLength, as some devices may set it to
     * a wrong length. */
    list_for_each_entry(report, &hid->report_enum[type].report_list, list)
    {
        /* align up ((nbit - 1) / 8 + 1) + report_id ? 1 : 0 */
        size = ((report->size - 1) >> 3) + 1 + hid->report_enum[type].numbered;
        if (*max < size)
            *max = size;
    }
}

static void uart_hid_free_buffers(struct uart_hid *uhid)
{
    if (uhid->irepbuf)
        kfree(uhid->irepbuf);

    if (uhid->idatbuf)
        kfree(uhid->idatbuf);

    if (uhid->odatbuf)
        kfree(uhid->odatbuf);

    if (uhid->irawbuf)
        kfree(uhid->irawbuf);

    kfifo_free(&uhid->rxfifo);

    uhid->irepbuf = NULL;
    uhid->idatbuf = NULL;
    uhid->odatbuf = NULL;
    uhid->irawbuf = NULL;
    uhid->recvbuf = NULL;

    uhid->irepsize = 0;
    uhid->idatsize = 0;
    uhid->odatsize = 0;
    uhid->irawsize = 0;
}

static int uart_hid_alloc_buffers(struct uart_hid *uhid, size_t irepsize, size_t idatsize, size_t odatsize)
{
    int ret;

    uhid->irepsize = UART_HID_HEADER_SIZE + irepsize;
    uhid->idatsize = UART_HID_HEADER_SIZE + idatsize;
    uhid->odatsize = sizeof(__le32) + /* dMagic */
                     sizeof(__le16) + /* wReg */
                     sizeof(__le16) + /* wCommand */
                     sizeof(u8) +     /* bReportId */
                     sizeof(__le16) + /* wReg */
                     sizeof(__le16) + /* wLength */
                     odatsize;
    uhid->irawsize = sizeof(__le32) + HID_MAX_DESCRIPTOR_SIZE;

    uhid->irepbuf = kzalloc(uhid->irepsize, GFP_KERNEL);
    uhid->idatbuf = kzalloc(uhid->idatsize, GFP_KERNEL);
    uhid->odatbuf = kzalloc(uhid->odatsize, GFP_KERNEL);
    uhid->irawbuf = kzalloc(uhid->irawsize, GFP_KERNEL);

    if (!uhid->irepbuf || !uhid->idatbuf || !uhid->odatbuf || !uhid->irawbuf) {
        uart_hid_free_buffers(uhid);
        return -ENOMEM;
    }

    /* A complete frame must fit even before HID parses the report sizes. */
    ret = kfifo_alloc(&uhid->rxfifo,
                      max3(uhid->irepsize, uhid->idatsize, uhid->irawsize),
                      GFP_KERNEL);
    if (ret)
        uart_hid_free_buffers(uhid);
    return ret;
}

static int uart_hid_get_raw_report(struct hid_device *hid,
                                   u8 report_type, u8 report_id,
                                   u8 *buf, size_t count)
{
    struct serdev_device *serdev = hid->driver_data;
    struct uart_hid      *uhid   = serdev_device_get_drvdata(serdev);
    int                   ret;

    if (report_type == HID_OUTPUT_REPORT)
        return -EINVAL;

    /* Byte 0 is the report_id. Report data starts at byte 1.*/
    buf[0] = report_id;
    if (report_id == 0x0) {
        /* Offset the return buffer by 1, so that the report ID
           will remain in byte 0. */
        buf++;
        count--;
    }

    mutex_lock(&uhid->reset_lock);
    ret = uart_hid_get_report(
        uhid,
        report_type == HID_FEATURE_REPORT ? UART_HID_RTYPE_FEATURE : UART_HID_RTYPE_INPUT,
        report_id, buf, count);
    mutex_unlock(&uhid->reset_lock);

    /* count also the report id */
    if (ret > 0 && (report_id == 0))
        ret++;

    return ret;
}

static int uart_hid_set_raw_report(struct hid_device *hid,
                                   u8 report_type, u8 report_id,
                                   const u8 *buf, size_t count, bool do_set)
{
    struct serdev_device *serdev = hid->driver_data;
    struct uart_hid      *uhid   = serdev_device_get_drvdata(serdev);
    int                   ret;

    if (report_type == HID_INPUT_REPORT)
        return -EINVAL;

    /* Byte 0 is the report_id. Report data starts at byte 1.*/
    if (report_id == 0x00) {
        /* Don't send the Report ID */
        buf++;
        count--;
    }

    mutex_lock(&uhid->reset_lock);

    ret = uart_hid_set_or_output_report(
        uhid,
        report_type == HID_FEATURE_REPORT ? UART_HID_RTYPE_FEATURE : UART_HID_RTYPE_OUTPUT,
        report_id, buf, count, do_set);

    mutex_unlock(&uhid->reset_lock);

    /* count also the report id */
    if (ret > 0 && (report_id == 0))
        ret++;

    return ret;
}

static int uart_hid_output_report(struct hid_device *hid, u8 *buf, size_t count)
{
    return uart_hid_set_raw_report(hid, HID_OUTPUT_REPORT, buf[0], buf, count, false);
}

static int uart_hid_raw_request(struct hid_device *hid, unsigned char reportnum,
                                __u8 *buf, size_t len, unsigned char rtype,
                                int reqtype)
{
    switch (reqtype) {
        case HID_REQ_GET_REPORT:
            return uart_hid_get_raw_report(hid, rtype, reportnum, buf, len);
        case HID_REQ_SET_REPORT:
            return uart_hid_set_raw_report(hid, rtype, reportnum, buf, len, true);
        default:
            return -EIO;
    }
}

static int uart_hid_parse(struct hid_device *hid)
{
    struct serdev_device *serdev = hid->driver_data;
    struct uart_hid      *uhid   = serdev_device_get_drvdata(serdev);
    struct uart_hid_desc *hdesc  = &uhid->hdesc;
    unsigned int          rsize;
    char                 *rdesc;
    int                   ret;
    int                   tries = 3;
    char                 *use_override;

    uart_hid_dbg(uhid, "%s\n", __func__);

    rsize = le16_to_cpu(hdesc->wReportDescLength);
    if (!rsize || rsize > HID_MAX_DESCRIPTOR_SIZE) {
        dbg_hid("weird size of report descriptor (%u)\n", rsize);
        return -EINVAL;
    }

    do {
        ret = uart_hid_hwreset(uhid);
        if (ret)
            msleep(1000);
    } while (tries-- > 0 && ret);

    if (ret)
        return ret;

    use_override = NULL;

    if (use_override) {
        rdesc = use_override;
        uart_hid_dbg(uhid, "using a hid report descriptor override\n");
    } else {
        rdesc = kzalloc(rsize, GFP_KERNEL);

        if (!rdesc) {
            dbg_hid("couldn't allocate rdesc memory\n");
            return -ENOMEM;
        }

        uart_hid_dbg(uhid, "fetching the hid report descriptor\n");

        ret = uart_hid_fetch_reg(uhid,
                                 uhid->hdesc.wReportDescRegister,
                                 rdesc, rsize);
        if (ret) {
            hid_err(hid, "reading report descriptor failed\n");
            kfree(rdesc);
            return -EIO;
        }
    }

    uart_hid_dbg(uhid, "report descriptor: %*ph\n", rsize, rdesc);

    ret = hid_parse_report(hid, rdesc, rsize);
    if (!use_override)
        kfree(rdesc);

    if (ret) {
        dbg_hid("parsing report descriptor failed\n");
        return ret;
    }

    return 0;
}

static int uart_hid_start(struct hid_device *hid)
{
    struct serdev_device *serdev = hid->driver_data;
    struct uart_hid      *uhid   = serdev_device_get_drvdata(serdev);
    int                   ret;
    unsigned int          irepsize;
    unsigned int          idatsize;
    unsigned int          odatsize;

    irepsize = HID_MIN_BUFFER_SIZE;
    uart_hid_find_max_report(hid, HID_INPUT_REPORT, &irepsize);
    if (irepsize > HID_MAX_BUFFER_SIZE)
        irepsize = HID_MAX_BUFFER_SIZE;

    idatsize = HID_MIN_BUFFER_SIZE;
    uart_hid_find_max_report(hid, HID_INPUT_REPORT, &idatsize);
    uart_hid_find_max_report(hid, HID_FEATURE_REPORT, &idatsize);
    if (idatsize > HID_MAX_BUFFER_SIZE)
        idatsize = HID_MAX_BUFFER_SIZE;

    odatsize = HID_MIN_BUFFER_SIZE;
    uart_hid_find_max_report(hid, HID_OUTPUT_REPORT, &odatsize);
    uart_hid_find_max_report(hid, HID_FEATURE_REPORT, &odatsize);
    if (odatsize > HID_MAX_BUFFER_SIZE)
        odatsize = HID_MAX_BUFFER_SIZE;

    /* The serdev port is already live while HID sizes its reports. */
    mutex_lock(&uhid->rx_lock);
    uart_hid_free_buffers(uhid);
    ret = uart_hid_alloc_buffers(uhid, irepsize, idatsize, odatsize);
    mutex_unlock(&uhid->rx_lock);
    return ret;
}

static void uart_hid_stop(struct hid_device *hid)
{
    hid->claimed = 0;
}

static int uart_hid_open(struct hid_device *hid)
{
    struct serdev_device *serdev = hid->driver_data;
    struct uart_hid      *uhid   = serdev_device_get_drvdata(serdev);

    uart_hid_set_work(uhid, UART_HID_WORK_START);

    set_bit(UART_HID_WORKING, &uhid->flags);
    return 0;
}

static void uart_hid_close(struct hid_device *hid)
{
    struct serdev_device *serdev = hid->driver_data;
    struct uart_hid      *uhid   = serdev_device_get_drvdata(serdev);

    clear_bit(UART_HID_WORKING, &uhid->flags);

    uart_hid_set_work(uhid, UART_HID_WORK_STOP);
}

struct hid_ll_driver uart_hid_ll_driver = {
    .parse         = uart_hid_parse,
    .start         = uart_hid_start,
    .stop          = uart_hid_stop,
    .open          = uart_hid_open,
    .close         = uart_hid_close,
    .output_report = uart_hid_output_report,
    .raw_request   = uart_hid_raw_request,
};
EXPORT_SYMBOL_GPL(uart_hid_ll_driver);

static const struct serdev_device_ops uart_hid_serdev_ops = {
    .receive_buf  = uart_hid_recv,
    .write_wakeup = serdev_device_write_wakeup,
};

static int uart_hid_fetch_hid_descriptor(struct uart_hid *uhid)
{
    struct uart_hid_desc *hdesc = &uhid->hdesc;
    unsigned int          dsize;
    int                   ret;

    /* uart hid fetch using a fixed descriptor size (30 bytes) */
    uart_hid_dbg(uhid, "fetching the hid descriptor\n");
    ret = uart_hid_fetch_reg(uhid,
                             uhid->hdesc.wHIDDescRegister,
                             &uhid->hdesc.wHIDDescLength,
                             (sizeof(uhid->hdesc) - sizeof(__le16)));
    if (ret) {
        dev_err(&uhid->serdev->dev,
                "failed to fetch hid descriptor: %d\n",
                ret);
        return -ENODEV;
    }

    uart_hid_dbg(uhid, "HID descriptor: %*ph\n",
                 (int)(sizeof(*hdesc) - sizeof(__le16)), &hdesc->wHIDDescLength);

    /* Validate the length of HID descriptor, the 4 first bytes:
     * bytes 0-1 -> length
     * bytes 2-3 -> bcdVersion (has to be 1.00) */
    /* check bcdVersion == 1.0 */
    if (le16_to_cpu(hdesc->bcdVersion) != 0x0100) {
        atomic64_inc(&uhid->stats->errors);
        dev_err(&uhid->serdev->dev,
                "unexpected hid descriptor bcdVersion (0x%04hx)\n",
                le16_to_cpu(hdesc->bcdVersion));
        return -ENODEV;
    }

    /* Descriptor length should be 30 bytes as per the specification */
    dsize = le16_to_cpu(hdesc->wHIDDescLength);
    if (dsize != (sizeof(struct uart_hid_desc) - sizeof(__le16))) {
        atomic64_inc(&uhid->stats->errors);
        dev_err(&uhid->serdev->dev,
                "weird size of hid descriptor (%u)\n", dsize);
        return -ENODEV;
    }
    dev_info(&uhid->serdev->dev,
             "HID descriptor OK: %04x:%04x, report descriptor %u bytes\n",
             le16_to_cpu(hdesc->wVendorID), le16_to_cpu(hdesc->wProductID),
             le16_to_cpu(hdesc->wReportDescLength));
    return 0;
}

static int uart_hid_core_power_up(struct uart_hid *uhid)
{
    if (!uhid->ops->power_up)
        return 0;

    return uhid->ops->power_up(uhid->ops);
}

static void uart_hid_core_power_down(struct uart_hid *uhid)
{
    if (!uhid->ops->power_down)
        return;

    uhid->ops->power_down(uhid->ops);
}

int uart_hid_core_probe(struct serdev_device *serdev, struct uarthid_ops *ops,
                        u16 hid_descriptor_address, u32 baudrate, u32 quirks)
{
    int                ret;
    struct uart_hid   *uhid;
    struct hid_device *hid;

    dbg_hid("hid probe called for serial %d\n", serdev->nr);

    uhid = devm_kzalloc(&serdev->dev, sizeof(*uhid), GFP_KERNEL);
    if (!uhid)
        return -ENOMEM;

    uhid->ops = ops;
    uhid->stats = uart_hid_port_stats(&serdev->dev);
    if (!uhid->stats)
        return -ENOMEM;

    ret = uart_hid_core_power_up(uhid);
    if (ret)
        return ret;

    serdev_device_set_drvdata(serdev, uhid);

    uhid->serdev = serdev;

    uhid->hdesc.wHIDDescRegister = cpu_to_le16(hid_descriptor_address);

    init_completion(&uhid->reply);
    mutex_init(&uhid->rx_lock);
    mutex_init(&uhid->reset_lock);

    /* we need to allocate the command buffer without knowing the maximum
     * size of the reports. Let's use HID_MIN_BUFFER_SIZE, then we do the
     * real computation later. */
    ret = uart_hid_alloc_buffers(uhid,
                                 HID_MIN_BUFFER_SIZE,
                                 HID_MIN_BUFFER_SIZE,
                                 HID_MIN_BUFFER_SIZE);
    if (ret < 0)
        goto err_powered;

    device_enable_async_suspend(&serdev->dev);

    serdev_device_set_client_ops(serdev, &uart_hid_serdev_ops);
    ret = serdev_device_open(serdev);
    if (ret) {
        dev_err(&serdev->dev, "unable to open device\n");
        goto err_powered;
    }

    uhid->baudrate = baudrate;
    ret            = serdev_device_set_baudrate(serdev, uhid->baudrate);
    if (ret != uhid->baudrate) {
        dev_err(&serdev->dev, "failed to set baudrate %u\n", uhid->baudrate);
        ret = -EINVAL;
        goto err_serdev;
    }

    serdev_device_set_flow_control(serdev, false);

    ret = uart_hid_fetch_hid_descriptor(uhid);
    if (ret)
        goto err_serdev;

    hid = hid_allocate_device();
    if (IS_ERR(hid)) {
        ret = PTR_ERR(hid);
        goto err_serdev;
    }

    uhid->hid = hid;

    hid->driver_data = serdev;
    hid->ll_driver   = &uart_hid_ll_driver;
    hid->dev.parent  = &serdev->dev;
    hid->bus         = BUS_RS232;
    hid->version     = le16_to_cpu(uhid->hdesc.wVersionID);
    hid->vendor      = le16_to_cpu(uhid->hdesc.wVendorID);
    hid->product     = le16_to_cpu(uhid->hdesc.wProductID);

    hid->initial_quirks = quirks;

    snprintf(hid->name, sizeof(hid->name), "%s %04X:%04X",
             dev_name(&serdev->dev), (u16)hid->vendor, (u16)hid->product);
    strscpy(hid->phys, dev_name(&serdev->dev), sizeof(hid->phys));

    uhid->quirks = uart_hid_lookup_quirk(hid->vendor, hid->product);

    ret = hid_add_device(hid);
    if (ret) {
        if (ret != -ENODEV)
            hid_err(serdev, "can't add hid device: %d\n", ret);
        goto err_mem_free;
    }

    atomic64_inc(&uhid->stats->enumerations);
    if (devm_device_add_group(&serdev->dev, &uart_hid_group))
        dev_warn(&serdev->dev, "UART-HID diagnostics unavailable\n");

    return 0;

err_mem_free:
    hid_destroy_device(hid);

err_serdev:
    serdev_device_close(serdev);

err_powered:
    uart_hid_core_power_down(uhid);
    uart_hid_free_buffers(uhid);
    return ret;
}
EXPORT_SYMBOL_GPL(uart_hid_core_probe);

void uart_hid_core_remove(struct serdev_device *serdev)
{
    struct uart_hid   *uhid = serdev_device_get_drvdata(serdev);
    struct hid_device *hid  = uhid->hid;

    hid_destroy_device(hid);

    serdev_device_close(serdev);

    uart_hid_free_buffers(uhid);

    uart_hid_core_power_down(uhid);
}
EXPORT_SYMBOL_GPL(uart_hid_core_remove);

#ifdef CONFIG_PM_SLEEP
static int uart_hid_core_suspend(struct device *dev)
{
    struct serdev_device *serdev = to_serdev_device(dev);
    struct uart_hid      *uhid   = serdev_device_get_drvdata(serdev);
    struct hid_device    *hid    = uhid->hid;
    int                   ret;

    ret = hid_driver_suspend(hid, PMSG_SUSPEND);
    if (ret < 0)
        return ret;

    /* Save some power */
    uart_hid_set_power(uhid, UART_HID_PWR_SLEEP);

    if (device_may_wakeup(&serdev->dev)) {
        hid_warn(hid, "Not supported remote wakeup\n");
    } else {
        /* Currently power down, unable to wake up from serdev */
        uart_hid_core_power_down(uhid);
    }

    return 0;
}

static int uart_hid_core_resume(struct device *dev)
{
    int                   ret;
    struct serdev_device *serdev = to_serdev_device(dev);
    struct uart_hid      *uhid   = serdev_device_get_drvdata(serdev);
    struct hid_device    *hid    = uhid->hid;

    if (device_may_wakeup(&serdev->dev)) {
        /* Resume device */
        ret = uart_hid_set_power(uhid, UART_HID_PWR_ON);
    } else {
        uart_hid_core_power_up(uhid);
        ret = uart_hid_hwreset(uhid);
    }

    if (ret)
        return ret;

    return hid_driver_reset_resume(hid);
}
#endif

const struct dev_pm_ops uart_hid_core_pm = {
    SET_SYSTEM_SLEEP_PM_OPS(uart_hid_core_suspend, uart_hid_core_resume)
};
EXPORT_SYMBOL_GPL(uart_hid_core_pm);

MODULE_DESCRIPTION("HID over UART core driver");
MODULE_AUTHOR("Egahp <2687434412@qq.com>");
MODULE_LICENSE("GPL");
