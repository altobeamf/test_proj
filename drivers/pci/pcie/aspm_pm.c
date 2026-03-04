// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe ASPM 电源管理回调接口
 *
 * 本文件将 ASPM 休眠/唤醒逻辑与 Linux 内核 PM 框架（struct dev_pm_ops）
 * 进行集成，提供标准的 suspend/resume/freeze/restore 回调。
 *
 * 支持的休眠路径：
 *   ┌────────────────┬──────────────────────────────────────────┐
 *   │  PM路径        │  ASPM处理策略                            │
 *   ├────────────────┼──────────────────────────────────────────┤
 *   │  S3 (STR)      │  关闭全部ASPM，唤醒后完整恢复            │
 *   │  S4 (STD)      │  关闭全部ASPM，唤醒后完整恢复            │
 *   │  runtime PM    │  保留L0s/L1，关闭L1SS                    │
 *   │  freeze (冻结) │  保存状态，不修改ASPM配置                 │
 *   └────────────────┴──────────────────────────────────────────┘
 *
 * 调用关系：
 *   pci_pm_suspend()
 *       └─ aspm_pci_pm_suspend()
 *              └─ pcie_aspm_save_state()
 *              └─ pcie_aspm_suspend()
 *
 *   pci_pm_resume()
 *       └─ aspm_pci_pm_resume()
 *              └─ pcie_aspm_restore_state()
 *              └─ pcie_aspm_resume()
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include "aspm.h"

/*
 * 每个PCIe设备的ASPM休眠上下文。
 * 由 aspm_pci_pm_suspend() 分配，由 aspm_pci_pm_resume() 使用并释放。
 * 通过 pci_dev->driver_data 或设备私有存储持有。
 */
struct aspm_pm_context {
	struct aspm_sleep_state	 upstream;	/* 上游端口休眠前寄存器快照 */
	struct aspm_sleep_state	 downstream;	/* 下游端设备休眠前寄存器快照 */
	bool			 saved;		/* 状态是否已成功保存 */
};

/* ========== 辅助：分配/获取每设备上下文 ========== */

static struct aspm_pm_context *aspm_pm_ctx_alloc(void)
{
	return kzalloc(sizeof(struct aspm_pm_context), GFP_KERNEL);
}

/* ========== S3/S4 休眠路径 ========== */

/**
 * aspm_pci_pm_suspend - S3/S4休眠前保存ASPM状态并关闭链路
 * @dev: PCIe设备
 *
 * 在PCI核心的 pci_pm_suspend() 完成设备D-state迁移之后、
 * 平台进入低功耗之前调用。
 *
 * 保存顺序（必须先保存后配置）：
 *   1. pcie_aspm_save_state()  — 快照寄存器到 ctx->upstream
 *   2. pcie_aspm_suspend()     — 按目标睡眠深度关闭ASPM
 *
 * 返回值：0 成功，-ENOMEM 内存分配失败。
 */
int aspm_pci_pm_suspend(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct aspm_pm_context *ctx;
	pm_message_t state = PMSG_SUSPEND;

	if (!pci_is_pcie(pdev) || !pdev->link_state)
		return 0;

	ctx = aspm_pm_ctx_alloc();
	if (!ctx)
		return -ENOMEM;

	/* 保存当前ASPM寄存器配置 */
	pcie_aspm_save_state(pdev, &ctx->upstream);
	ctx->saved = ctx->upstream.valid;

	/* 同步保存下游端设备状态（若存在） */
	if (pdev->subordinate) {
		struct pci_dev *child;
		list_for_each_entry(child, &pdev->subordinate->devices,
				    bus_list) {
			if (pci_is_pcie(child) && child->link_state) {
				pcie_aspm_save_state(child,
						     &ctx->downstream);
				break; /* 仅处理第一个端点，足以代表该链路 */
			}
		}
	}

	/* 按目标休眠状态关闭ASPM */
	pcie_aspm_suspend(pdev, state);

	/*
	 * 将上下文指针挂载到设备，供resume时取回。
	 * 实际内核实现中可用 dev->driver_data 或独立的pm_data字段。
	 */
	dev->driver_data = ctx;

	dev_dbg(dev, "ASPM PM: S3/S4休眠前处理完成 (saved=%d)\n",
		ctx->saved);
	return 0;
}

/**
 * aspm_pci_pm_resume - S3/S4唤醒后恢复ASPM状态
 * @dev: PCIe设备
 *
 * 在PCIe链路完成重训练（Link Retrain）之后、
 * PCI核心的 pci_pm_resume() 恢复设备D0之前调用。
 *
 * 恢复顺序（先恢复链路参数，再恢复端点驱动）：
 *   1. pcie_aspm_restore_state() — 按快照恢复寄存器
 *   2. pcie_aspm_resume()        — 重新使能ASPM
 */
void aspm_pci_pm_resume(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct aspm_pm_context *ctx;

	if (!pci_is_pcie(pdev) || !pdev->link_state)
		return;

	ctx = dev->driver_data;
	if (!ctx)
		return;

	if (ctx->saved) {
		/* 先恢复下游端点的L1SS配置（若之前已保存） */
		if (ctx->downstream.valid && pdev->subordinate) {
			struct pci_dev *child;
			list_for_each_entry(child,
					    &pdev->subordinate->devices,
					    bus_list) {
				if (pci_is_pcie(child) && child->link_state) {
					pcie_aspm_restore_state(child,
							&ctx->downstream);
					break;
				}
			}
		}

		/* 恢复上游端口的ASPM配置 */
		pcie_aspm_restore_state(pdev, &ctx->upstream);
	}

	/* 触发完整的ASPM重新使能 */
	pcie_aspm_resume(pdev);

	dev_dbg(dev, "ASPM PM: S3/S4唤醒后处理完成\n");

	/* 释放休眠上下文 */
	kfree(ctx);
	dev->driver_data = NULL;
}

/* ========== S4 Hibernate 特殊处理 ========== */

/**
 * aspm_pci_pm_freeze - Hibernate冻结阶段保存ASPM状态
 * @dev: PCIe设备
 *
 * freeze阶段（Hibernate的第一阶段）仅保存状态，
 * 不修改ASPM配置（保持设备正常运行以完成内存镜像写入）。
 */
int aspm_pci_pm_freeze(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct aspm_pm_context *ctx;

	if (!pci_is_pcie(pdev) || !pdev->link_state)
		return 0;

	ctx = aspm_pm_ctx_alloc();
	if (!ctx)
		return -ENOMEM;

	/* freeze阶段只保存，不关闭ASPM（内存镜像期间需要链路正常） */
	pcie_aspm_save_state(pdev, &ctx->upstream);
	ctx->saved = ctx->upstream.valid;

	dev->driver_data = ctx;

	dev_dbg(dev, "ASPM PM: Hibernate冻结阶段状态已保存 (valid=%d)\n",
		ctx->saved);
	return 0;
}

/**
 * aspm_pci_pm_poweroff - Hibernate断电前关闭ASPM
 * @dev: PCIe设备
 *
 * poweroff阶段在内存镜像写完后执行，此时可以安全关闭ASPM。
 */
int aspm_pci_pm_poweroff(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	pm_message_t state = PMSG_HIBERNATE;

	if (!pci_is_pcie(pdev) || !pdev->link_state)
		return 0;

	pcie_aspm_suspend(pdev, state);

	dev_dbg(dev, "ASPM PM: Hibernate断电前已关闭ASPM\n");
	return 0;
}

/**
 * aspm_pci_pm_restore - Hibernate唤醒后恢复ASPM状态
 * @dev: PCIe设备
 *
 * 系统从Hibernate镜像恢复后调用，语义与resume相同。
 */
void aspm_pci_pm_restore(struct device *dev)
{
	/* Hibernate恢复流程与S3 resume完全相同 */
	aspm_pci_pm_resume(dev);
}

/* ========== Runtime PM 路径 ========== */

/**
 * aspm_pci_runtime_suspend - Runtime PM挂起时的ASPM处理
 * @dev: PCIe设备
 *
 * Runtime suspend通常由设备驱动在设备空闲时触发，
 * 此时链路进入L1/L1SS以节省动态功耗，但保持热插拔就绪。
 *
 * 与系统级休眠不同，runtime suspend期间：
 * - 保留L1和L1SS（不完全关闭ASPM）
 * - 使能时钟电源管理以进一步节省待机功耗
 * - 不保存寄存器快照（恢复时仅重新配置，不做寄存器级恢复）
 */
int aspm_pci_runtime_suspend(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	pm_message_t state = PMSG_AUTO_SUSPEND;

	if (!pci_is_pcie(pdev) || !pdev->link_state)
		return 0;

	/*
	 * Runtime suspend保留L0s和L1，关闭L1SS。
	 * pcie_aspm_suspend()内部会根据 PM_EVENT_AUTO_SUSPEND 事件码
	 * 选择保留L0s/L1的策略。
	 */
	pcie_aspm_suspend(pdev, state);

	/* Runtime suspend期间使能ClkPM以降低Refclk功耗 */
	if (pcie_clkpm_capable(pdev))
		pcie_clkpm_set(pdev, true);

	dev_dbg(dev, "ASPM PM: Runtime suspend已配置\n");
	return 0;
}

/**
 * aspm_pci_runtime_resume - Runtime PM恢复时的ASPM处理
 * @dev: PCIe设备
 *
 * 设备从runtime suspend唤醒时，恢复ASPM到策略允许的最优状态。
 */
int aspm_pci_runtime_resume(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);

	if (!pci_is_pcie(pdev) || !pdev->link_state)
		return 0;

	pcie_aspm_resume(pdev);

	dev_dbg(dev, "ASPM PM: Runtime resume已完成\n");
	return 0;
}

/* ========== PM ops结构体（供PCI核心注册使用） ========== */

/**
 * aspm_pm_ops - PCIe ASPM电源管理操作集
 *
 * 由PCI核心在注册PCIe Root Port/Switch时注册到PM框架。
 * 各回调对应不同的休眠/唤醒阶段。
 */
const struct dev_pm_ops aspm_pm_ops = {
	.suspend         = aspm_pci_pm_suspend,
	.resume          = aspm_pci_pm_resume,
	.freeze          = aspm_pci_pm_freeze,
	.thaw            = aspm_pci_pm_resume,   /* thaw = freeze的逆操作 */
	.poweroff        = aspm_pci_pm_poweroff,
	.restore         = aspm_pci_pm_restore,
	.runtime_suspend = aspm_pci_runtime_suspend,
	.runtime_resume  = aspm_pci_runtime_resume,
};
EXPORT_SYMBOL_GPL(aspm_pm_ops);

/* ========== 模块信息 ========== */

MODULE_DESCRIPTION("PCIe ASPM Active State Power Management - 休眠/唤醒支持");
MODULE_AUTHOR("PCIe Power Management Team");
MODULE_LICENSE("GPL v2");
