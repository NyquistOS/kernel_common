// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek BL31 log reader
 *
 * TF-A's BL31 on MediaTek SoCs writes its messages (boot banner, warnings,
 * the SPM's wake-up reasons, crash dumps) to a ring buffer in a reserved
 * memory region carrying compatible = "mediatek,atf-log-reserved". The
 * region starts with a control block:
 *
 *   0x00 u64 log_addr          physical address of the ring
 *   0x08 u64 log_size          size of the ring
 *   0x10 u32 write_offset      where BL31 writes the next character
 *   0x14 u32 read_offset       owned by the reader, unused here
 *   0x28 u32 total_write_count characters written since BL31 started
 *
 * BL31 never waits for a reader. This driver exposes a snapshot of the ring,
 * oldest character first, as debugfs file mtk_atf_log.
 */

#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/overflow.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/vmalloc.h>

#define ATF_LOG_CTRL_SIZE		0x200
#define ATF_LOG_ADDR			0x00
#define ATF_LOG_SIZE			0x08
#define ATF_LOG_WRITE_OFFSET		0x10
#define ATF_LOG_TOTAL_WRITE_COUNT	0x28

struct mtk_atf_log {
	void *base;		/* the whole region, write-combined */
	const u8 *ring;
	u32 size;
	struct dentry *file;
};

struct mtk_atf_log_snapshot {
	size_t len;
	char buf[];
};

static struct mtk_atf_log atf_log;

static u32 mtk_atf_log_ctrl(unsigned int offset)
{
	return READ_ONCE(*(u32 *)(atf_log.base + offset));
}

/* Copy the ring, oldest character first */
static int mtk_atf_log_open(struct inode *inode, struct file *file)
{
	struct mtk_atf_log_snapshot *snap;
	u32 wr, total, size = atf_log.size;

	wr = mtk_atf_log_ctrl(ATF_LOG_WRITE_OFFSET);
	total = mtk_atf_log_ctrl(ATF_LOG_TOTAL_WRITE_COUNT);
	/* BL31 writes a character before it moves the write offset */
	rmb();
	if (wr >= size)
		return -EIO;

	snap = vmalloc(struct_size(snap, buf, size));
	if (!snap)
		return -ENOMEM;

	if (total > wr) {
		/* Wrapped: [wr, size) is older than [0, wr) */
		memcpy(snap->buf, atf_log.ring + wr, size - wr);
		memcpy(snap->buf + size - wr, atf_log.ring, wr);
		snap->len = size;
	} else {
		memcpy(snap->buf, atf_log.ring, wr);
		snap->len = wr;
	}

	file->private_data = snap;
	return 0;
}

static ssize_t mtk_atf_log_read(struct file *file, char __user *ubuf,
				size_t count, loff_t *ppos)
{
	struct mtk_atf_log_snapshot *snap = file->private_data;

	return simple_read_from_buffer(ubuf, count, ppos, snap->buf, snap->len);
}

static int mtk_atf_log_release(struct inode *inode, struct file *file)
{
	vfree(file->private_data);
	return 0;
}

static const struct file_operations mtk_atf_log_fops = {
	.owner = THIS_MODULE,
	.open = mtk_atf_log_open,
	.read = mtk_atf_log_read,
	.release = mtk_atf_log_release,
	.llseek = default_llseek,
};

static int __init mtk_atf_log_init(void)
{
	struct reserved_mem *rmem;
	struct device_node *np;
	u64 log_addr, log_size;

	np = of_find_compatible_node(NULL, NULL, "mediatek,atf-log-reserved");
	if (!np)
		return -ENODEV;

	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem || rmem->size <= ATF_LOG_CTRL_SIZE)
		return -ENODEV;

	/* BL31 maps the region non-cacheable: no cache maintenance needed */
	atf_log.base = memremap(rmem->base, rmem->size, MEMREMAP_WC);
	if (!atf_log.base)
		return -ENOMEM;

	/* Only trust a control block that describes this region */
	log_addr = READ_ONCE(*(u64 *)(atf_log.base + ATF_LOG_ADDR));
	log_size = READ_ONCE(*(u64 *)(atf_log.base + ATF_LOG_SIZE));
	if (log_addr != rmem->base + ATF_LOG_CTRL_SIZE ||
	    log_size != rmem->size - ATF_LOG_CTRL_SIZE) {
		pr_err("mtk-atf-log: no BL31 log at %pa\n", &rmem->base);
		memunmap(atf_log.base);
		return -ENODEV;
	}

	atf_log.ring = atf_log.base + ATF_LOG_CTRL_SIZE;
	atf_log.size = log_size;
	atf_log.file = debugfs_create_file("mtk_atf_log", 0400, NULL, NULL,
					   &mtk_atf_log_fops);
	return 0;
}

static void __exit mtk_atf_log_exit(void)
{
	debugfs_remove(atf_log.file);
	memunmap(atf_log.base);
}

module_init(mtk_atf_log_init);
module_exit(mtk_atf_log_exit);

MODULE_DESCRIPTION("MediaTek BL31 log reader");
MODULE_LICENSE("GPL");
