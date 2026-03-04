/* SPDX-License-Identifier: GPL-2.0 */
/*
 * PCIe Active State Power Management (ASPM) - 休眠/唤醒支持
 *
 * 本文件定义了PCIe ASPM休眠状态管理所需的数据结构和接口。
 * ASPM允许PCIe链路在空闲时进入低功耗状态（L0s、L1、L1.1、L1.2），
 * 并在系统休眠（suspend/hibernate）时保存和恢复链路配置。
 */
#ifndef _PCIE_ASPM_H
#define _PCIE_ASPM_H

#include <linux/types.h>
#include <linux/pci.h>
#include <linux/pm.h>

/* ASPM链路状态标志位 */
#define ASPM_STATE_L0S_UP	(1 << 0)  /* 上行方向L0s */
#define ASPM_STATE_L0S_DW	(1 << 1)  /* 下行方向L0s */
#define ASPM_STATE_L1		(1 << 2)  /* L1状态 */
#define ASPM_STATE_L1_1		(1 << 3)  /* L1.1（ASPM L1 SS） */
#define ASPM_STATE_L1_2		(1 << 4)  /* L1.2（ASPM L1 SS） */
#define ASPM_STATE_L1_1_PCIPM	(1 << 5)  /* PCI-PM L1.1 */
#define ASPM_STATE_L1_2_PCIPM	(1 << 6)  /* PCI-PM L1.2 */

#define ASPM_STATE_L0S		(ASPM_STATE_L0S_UP | ASPM_STATE_L0S_DW)
#define ASPM_STATE_L1SS		(ASPM_STATE_L1_1 | ASPM_STATE_L1_2 | \
				 ASPM_STATE_L1_1_PCIPM | ASPM_STATE_L1_2_PCIPM)
#define ASPM_STATE_ALL		(ASPM_STATE_L0S | ASPM_STATE_L1 | ASPM_STATE_L1SS)

/*
 * L1 Sub-States寄存器偏移（相对于L1SS能力基地址）
 */
#define PCI_L1SS_CAP		0x04	/* L1 Sub-States能力寄存器 */
#define PCI_L1SS_CTL1		0x08	/* L1 Sub-States控制寄存器1 */
#define PCI_L1SS_CTL2		0x0C	/* L1 Sub-States控制寄存器2 */

/* L1SS控制寄存器1位定义 */
#define PCI_L1SS_CTL1_PCIPM_L1_2	(1 << 0)
#define PCI_L1SS_CTL1_PCIPM_L1_1	(1 << 1)
#define PCI_L1SS_CTL1_ASPM_L1_2	(1 << 2)
#define PCI_L1SS_CTL1_ASPM_L1_1	(1 << 3)
#define PCI_L1SS_CTL1_L1SS_MASK	0xF
#define PCI_L1SS_CTL1_CM_RESTORE_TIME	0xFF00	/* Common_Mode_Restore_Time */
#define PCI_L1SS_CTL1_LTR_L12_TH_VALUE	0x3FF00000
#define PCI_L1SS_CTL1_LTR_L12_TH_SCALE	0xE0000000

/**
 * struct aspm_latency - ASPM延迟参数
 * @l0s: L0s进入/退出延迟（纳秒）
 * @l1:  L1进入/退出延迟（微秒）
 */
struct aspm_latency {
	u32 l0s;
	u32 l1;
};

/**
 * struct pcie_link_state - PCIe链路ASPM状态
 * @pdev:          根端口或上游端口PCIe设备
 * @child:         下游端口PCIe设备
 * @parent:        父链路状态（上级链路）
 * @children:      子链路状态链表
 * @sibling:       同级链路状态链表节点
 * @downstream:    链路下游端设备
 * @l1ss_cap_ptr:  上游端L1SS能力寄存器偏移
 * @child_l1ss_cap_ptr: 下游端L1SS能力寄存器偏移
 * @aspm_support:  硬件支持的ASPM状态集合
 * @aspm_enabled:  当前已启用的ASPM状态集合
 * @aspm_capable:  链路双端协商后可用的ASPM状态集合
 * @aspm_default:  BIOS默认的ASPM状态集合
 * @aspm_disable:  被禁用的ASPM状态集合（策略控制）
 * @latency_up:    上行方向延迟参数
 * @latency_dw:    下行方向延迟参数
 * @acceptable:    各子设备可接受的最大延迟
 * @clkpm_capable: 是否支持时钟电源管理
 * @clkpm_enabled: 时钟电源管理是否已启用
 * @clkpm_default: BIOS默认时钟电源管理状态
 * @clkpm_disable: 时钟电源管理是否被策略禁用
 */
struct pcie_link_state {
	struct pci_dev		*pdev;
	struct pci_dev		*downstream;
	struct pcie_link_state	*parent;
	struct list_head	siblings;
	struct list_head	children;
	struct list_head	link;

	u32			l1ss_cap_ptr;
	u32			child_l1ss_cap_ptr;

	u32			aspm_support;
	u32			aspm_enabled;
	u32			aspm_capable;
	u32			aspm_default;
	u32			aspm_disable;

	struct aspm_latency	latency_up;
	struct aspm_latency	latency_dw;
	struct aspm_latency	acceptable[8];

	u32			clkpm_capable  : 1;
	u32			clkpm_enabled  : 1;
	u32			clkpm_default  : 1;
	u32			clkpm_disable  : 1;
};

/**
 * struct aspm_sleep_state - ASPM休眠时保存的寄存器状态
 * @lnkctl:        链路控制寄存器值（含ASPM使能位）
 * @l1ss_ctl1:     L1 Sub-States控制寄存器1值
 * @l1ss_ctl2:     L1 Sub-States控制寄存器2值
 * @devctl2:       设备控制寄存器2值（含LTR使能）
 * @aspm_enabled:  休眠前的ASPM使能状态掩码
 * @clkpm_enabled: 休眠前的时钟电源管理使能状态
 * @valid:         该结构体数据是否有效
 */
struct aspm_sleep_state {
	u16	lnkctl;
	u32	l1ss_ctl1;
	u32	l1ss_ctl2;
	u16	devctl2;
	u32	aspm_enabled;
	u8	clkpm_enabled;
	u8	valid;
};

/* ========== 对外接口声明 ========== */

/* 初始化与清理 */
void pcie_aspm_init_link_state(struct pci_dev *pdev);
void pcie_aspm_exit_link_state(struct pci_dev *pdev);
void pcie_aspm_powersave_config(struct pci_dev *pdev, bool enable);

/* 休眠/唤醒接口 */
int  pcie_aspm_suspend(struct pci_dev *pdev, pm_message_t state);
void pcie_aspm_resume(struct pci_dev *pdev);
void pcie_aspm_save_state(struct pci_dev *pdev, struct aspm_sleep_state *s);
void pcie_aspm_restore_state(struct pci_dev *pdev,
			     const struct aspm_sleep_state *s);

/* 状态查询与控制 */
bool pcie_aspm_enabled(struct pci_dev *pdev);
void pcie_aspm_pm_state_change(struct pci_dev *pdev, bool suspend);
int  pcie_aspm_get_policy(struct pci_dev *pdev, u32 *policy);
int  pcie_aspm_set_policy(struct pci_dev *pdev, u32 policy);

/* 时钟电源管理 */
void pcie_clkpm_set(struct pci_dev *pdev, bool enable);
bool pcie_clkpm_capable(struct pci_dev *pdev);

#endif /* _PCIE_ASPM_H */
