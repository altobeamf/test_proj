// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe Active State Power Management (ASPM) 休眠/唤醒核心实现
 *
 * 本文件实现了PCIe ASPM在系统休眠（suspend to RAM / hibernate）过程中
 * 的状态保存、链路低功耗配置以及唤醒后的状态恢复逻辑。
 *
 * PCIe ASPM链路状态层次：
 *   L0  —— 正常工作状态（全速）
 *   L0s —— 快速进入/退出低功耗（~ns级）
 *   L1  —— 较深低功耗（~μs级）
 *   L1.1 / L1.2 —— L1 Sub-States，更低功耗（需要硬件支持）
 *
 * 休眠流程：
 *   1. pcie_aspm_pm_state_change(suspend=true)
 *      └─ pcie_aspm_save_state()   保存当前寄存器值到 aspm_sleep_state
 *      └─ pcie_aspm_disable_link() 根据目标睡眠状态关闭/调整ASPM
 *
 * 唤醒流程：
 *   1. pcie_aspm_pm_state_change(suspend=false)
 *      └─ pcie_aspm_restore_state() 从 aspm_sleep_state 恢复寄存器
 *      └─ pcie_aspm_enable_link()   重新使能ASPM
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/pci-aspm.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/jiffies.h>

#include "aspm.h"

/* 全局ASPM链路状态链表及其保护锁 */
static LIST_HEAD(link_list);
static DEFINE_MUTEX(aspm_lock);

/* ========== 内部辅助函数 ========== */

/**
 * pcie_get_lnkctl - 读取PCIe链路控制寄存器
 * @pdev: PCIe设备
 *
 * 返回16位链路控制寄存器值，失败返回0。
 */
static u16 pcie_get_lnkctl(struct pci_dev *pdev)
{
	u16 val = 0;
	int pos;

	pos = pci_find_capability(pdev, PCI_CAP_ID_EXP);
	if (pos)
		pci_read_config_word(pdev, pos + PCI_EXP_LNKCTL, &val);
	return val;
}

/**
 * pcie_set_lnkctl - 写入PCIe链路控制寄存器
 * @pdev: PCIe设备
 * @val:  要写入的16位值
 */
static void pcie_set_lnkctl(struct pci_dev *pdev, u16 val)
{
	int pos;

	pos = pci_find_capability(pdev, PCI_CAP_ID_EXP);
	if (pos)
		pci_write_config_word(pdev, pos + PCI_EXP_LNKCTL, val);
}

/**
 * aspm_calc_l0s_latency - 将L0s延迟编码值转换为纳秒
 * @reg_val: 寄存器中的3位编码值（0~7）
 *
 * 依据PCIe规范 Table 7-13 进行转换。
 */
static u32 aspm_calc_l0s_latency(u32 reg_val)
{
	/* 编码 0~5 对应 64/128/256/512/1024/2048 ns, 6~7 均为 >4096 ns */
	if (reg_val == 0x7)
		return 4096 * 2; /* 保守取值 */
	return (64 << reg_val);
}

/**
 * aspm_calc_l1_latency - 将L1延迟编码值转换为微秒
 * @reg_val: 寄存器中的3位编码值（0~7）
 *
 * 依据PCIe规范 Table 7-12 进行转换。
 */
static u32 aspm_calc_l1_latency(u32 reg_val)
{
	/* 编码 0~5 对应 1/2/4/8/16/32 μs, 6~7 均为 >64 μs */
	if (reg_val == 0x7)
		return 64 * 2;
	return (1 << reg_val);
}

/**
 * pcie_aspm_check_latency - 检查设备对L0s/L1延迟的承受能力
 * @pdev:  PCIe设备（端点）
 * @link:  所在链路的ASPM状态结构
 *
 * 若设备声明的可接受最大延迟 < 链路实际延迟，则禁止对应ASPM状态，
 * 以避免链路因延迟过长而导致设备超时。
 */
static void pcie_aspm_check_latency(struct pci_dev *pdev,
				    struct pcie_link_state *link)
{
	u32 latency, acceptable, lnkcap;
	int pos;

	pos = pci_find_capability(pdev, PCI_CAP_ID_EXP);
	if (!pos)
		return;

	pci_read_config_dword(pdev, pos + PCI_EXP_LNKCAP, &lnkcap);

	/* 检查L0s上行方向 */
	latency = link->latency_up.l0s;
	acceptable = aspm_calc_l0s_latency(
		(lnkcap >> 12) & 0x7); /* L0s Acceptable Latency */
	if (latency > acceptable)
		link->aspm_capable &= ~ASPM_STATE_L0S_UP;

	/* 检查L0s下行方向 */
	latency = link->latency_dw.l0s;
	acceptable = aspm_calc_l0s_latency(
		(lnkcap >> 15) & 0x7); /* L1 Acceptable Latency 的前半段 */
	if (latency > acceptable)
		link->aspm_capable &= ~ASPM_STATE_L0S_DW;

	/* 检查L1 */
	latency = link->latency_dw.l1;
	acceptable = aspm_calc_l1_latency(
		(lnkcap >> 15) & 0x7);
	if (latency > acceptable)
		link->aspm_capable &= ~ASPM_STATE_L1;
}

/* ========== L1 Sub-States（L1SS）支持 ========== */

/**
 * pcie_aspm_l1ss_capable - 检测链路双端是否均支持L1SS
 * @link: 链路ASPM状态结构
 *
 * L1SS需要Root Port和端点同时支持，才能协商使能。
 */
static bool pcie_aspm_l1ss_capable(struct pcie_link_state *link)
{
	struct pci_dev *parent = link->pdev;
	struct pci_dev *child  = link->downstream;
	u32 parent_cap, child_cap;

	if (!link->l1ss_cap_ptr || !link->child_l1ss_cap_ptr)
		return false;

	pci_read_config_dword(parent, link->l1ss_cap_ptr + PCI_L1SS_CAP,
			      &parent_cap);
	pci_read_config_dword(child, link->child_l1ss_cap_ptr + PCI_L1SS_CAP,
			      &child_cap);

	/* 双端均需声明支持 L1 PM Substates */
	return !!(parent_cap & 0xF) && !!(child_cap & 0xF);
}

/**
 * pcie_config_aspm_l1ss - 配置L1 Sub-States使能
 * @link:   链路ASPM状态结构
 * @enable: true=使能, false=禁用
 *
 * 按照PCIe规范顺序：先配置端点，再配置Root Port。
 * 禁用时顺序相反。
 */
static void pcie_config_aspm_l1ss(struct pcie_link_state *link, bool enable)
{
	u32 val, mask;
	struct pci_dev *parent = link->pdev;
	struct pci_dev *child  = link->downstream;

	if (!link->l1ss_cap_ptr || !link->child_l1ss_cap_ptr)
		return;

	mask = PCI_L1SS_CTL1_L1SS_MASK;
	val  = enable ? (link->aspm_capable & ASPM_STATE_L1SS ?
			 mask : 0) : 0;

	if (enable) {
		/* 使能顺序：先端点，后Root Port */
		pci_write_config_dword(child,
			link->child_l1ss_cap_ptr + PCI_L1SS_CTL1, val);
		pci_write_config_dword(parent,
			link->l1ss_cap_ptr + PCI_L1SS_CTL1, val);
	} else {
		/* 禁用顺序：先Root Port，后端点 */
		pci_write_config_dword(parent,
			link->l1ss_cap_ptr + PCI_L1SS_CTL1, 0);
		pci_write_config_dword(child,
			link->child_l1ss_cap_ptr + PCI_L1SS_CTL1, 0);
	}
}

/* ========== 时钟电源管理（ClkPM） ========== */

/**
 * pcie_clkpm_capable - 检测设备是否支持时钟电源管理
 * @pdev: PCIe设备
 */
bool pcie_clkpm_capable(struct pci_dev *pdev)
{
	u32 lnkcap;
	int pos;

	pos = pci_find_capability(pdev, PCI_CAP_ID_EXP);
	if (!pos)
		return false;

	pci_read_config_dword(pdev, pos + PCI_EXP_LNKCAP, &lnkcap);
	return !!(lnkcap & PCI_EXP_LNKCAP_CLKPM);
}

/**
 * pcie_clkpm_set - 设置时钟电源管理状态
 * @pdev:   PCIe设备
 * @enable: true=使能, false=禁用
 *
 * 修改链路控制寄存器中的 Enable Clock Power Management 位。
 */
void pcie_clkpm_set(struct pci_dev *pdev, bool enable)
{
	u16 lnkctl;
	int pos;

	pos = pci_find_capability(pdev, PCI_CAP_ID_EXP);
	if (!pos)
		return;

	pci_read_config_word(pdev, pos + PCI_EXP_LNKCTL, &lnkctl);

	if (enable)
		lnkctl |= PCI_EXP_LNKCTL_CLKREQ_EN;
	else
		lnkctl &= ~PCI_EXP_LNKCTL_CLKREQ_EN;

	pci_write_config_word(pdev, pos + PCI_EXP_LNKCTL, lnkctl);
}

/* ========== ASPM状态配置 ========== */

/**
 * pcie_config_aspm_link - 配置链路ASPM状态
 * @link:  链路ASPM状态结构
 * @state: 要使能的ASPM状态集合（ASPM_STATE_*位掩码）
 *
 * 同时更新父端（Root Port）和子端（Endpoint/Switch）的
 * 链路控制寄存器 ASPM Control 字段。
 */
static void pcie_config_aspm_link(struct pcie_link_state *link, u32 state)
{
	u32 upstream = 0, dwstream = 0;
	struct pci_dev *child  = link->downstream;
	struct pci_dev *parent = link->pdev;
	u16 reg16;

	/* 根据请求状态构建寄存器写入值 */
	if (state & ASPM_STATE_L0S_UP)
		upstream |= PCI_EXP_LNKCTL_ASPM_L0S;
	if (state & ASPM_STATE_L0S_DW)
		dwstream |= PCI_EXP_LNKCTL_ASPM_L0S;
	if (state & (ASPM_STATE_L1 | ASPM_STATE_L1SS)) {
		upstream |= PCI_EXP_LNKCTL_ASPM_L1;
		dwstream |= PCI_EXP_LNKCTL_ASPM_L1;
	}

	/* 配置L1 Sub-States */
	if (state & ASPM_STATE_L1SS)
		pcie_config_aspm_l1ss(link, true);
	else
		pcie_config_aspm_l1ss(link, false);

	/* 写入下游端链路控制寄存器 */
	reg16 = pcie_get_lnkctl(child);
	reg16 &= ~PCI_EXP_LNKCTL_ASPMC;
	reg16 |= dwstream;
	pcie_set_lnkctl(child, reg16);

	/* 写入上游端链路控制寄存器 */
	reg16 = pcie_get_lnkctl(parent);
	reg16 &= ~PCI_EXP_LNKCTL_ASPMC;
	reg16 |= upstream;
	pcie_set_lnkctl(parent, reg16);

	link->aspm_enabled = state;
}

/* ========== 休眠状态保存与恢复 ========== */

/**
 * pcie_aspm_save_state - 保存ASPM寄存器到休眠状态结构
 * @pdev: PCIe上游端口设备（Root Port或Switch的上游端口）
 * @s:    用于保存状态的结构体指针
 *
 * 在系统进入休眠前调用，将当前ASPM配置快照保存到 @s，
 * 以便唤醒后由 pcie_aspm_restore_state() 恢复。
 */
void pcie_aspm_save_state(struct pci_dev *pdev, struct aspm_sleep_state *s)
{
	struct pcie_link_state *link;
	int pos, l1ss;

	if (!s)
		return;

	memset(s, 0, sizeof(*s));

	mutex_lock(&aspm_lock);

	/* 查找对应的链路状态结构 */
	link = pdev->link_state;
	if (!link) {
		mutex_unlock(&aspm_lock);
		return;
	}

	pos = pci_find_capability(pdev, PCI_CAP_ID_EXP);
	if (!pos) {
		mutex_unlock(&aspm_lock);
		return;
	}

	/* 保存链路控制寄存器（包含ASPM使能位和ClkPM位） */
	pci_read_config_word(pdev, pos + PCI_EXP_LNKCTL, &s->lnkctl);

	/* 保存设备控制寄存器2（包含LTR使能位） */
	pci_read_config_word(pdev, pos + PCI_EXP_DEVCTL2, &s->devctl2);

	/* 保存L1 Sub-States控制寄存器 */
	l1ss = link->l1ss_cap_ptr;
	if (l1ss) {
		pci_read_config_dword(pdev, l1ss + PCI_L1SS_CTL1,
				      &s->l1ss_ctl1);
		pci_read_config_dword(pdev, l1ss + PCI_L1SS_CTL2,
				      &s->l1ss_ctl2);
	}

	s->aspm_enabled  = link->aspm_enabled;
	s->clkpm_enabled = link->clkpm_enabled;
	s->valid         = 1;

	mutex_unlock(&aspm_lock);

	pci_dbg(pdev, "ASPM: 已保存休眠前状态 lnkctl=0x%04x l1ss_ctl1=0x%08x\n",
		s->lnkctl, s->l1ss_ctl1);
}

/**
 * pcie_aspm_restore_state - 从休眠状态结构恢复ASPM寄存器
 * @pdev: PCIe上游端口设备
 * @s:    保存了休眠前状态的结构体指针
 *
 * 在系统从休眠唤醒、链路重新训练完成后调用。
 * 按照 PCIe 规范要求的顺序恢复 L1SS → ASPM → ClkPM。
 */
void pcie_aspm_restore_state(struct pci_dev *pdev,
			     const struct aspm_sleep_state *s)
{
	struct pcie_link_state *link;
	int pos, l1ss;
	u16 lnkctl;

	if (!s || !s->valid)
		return;

	mutex_lock(&aspm_lock);

	link = pdev->link_state;
	if (!link) {
		mutex_unlock(&aspm_lock);
		return;
	}

	pos = pci_find_capability(pdev, PCI_CAP_ID_EXP);
	if (!pos) {
		mutex_unlock(&aspm_lock);
		return;
	}

	/* Step 1：先恢复L1 Sub-States控制寄存器（须在L1使能前配置） */
	l1ss = link->l1ss_cap_ptr;
	if (l1ss) {
		pci_write_config_dword(pdev, l1ss + PCI_L1SS_CTL2,
				       s->l1ss_ctl2);
		pci_write_config_dword(pdev, l1ss + PCI_L1SS_CTL1,
				       s->l1ss_ctl1);
	}

	/* Step 2：恢复设备控制寄存器2（LTR使能等） */
	pci_write_config_word(pdev, pos + PCI_EXP_DEVCTL2, s->devctl2);

	/* Step 3：恢复链路控制寄存器（ASPM Control + ClkPM） */
	pci_read_config_word(pdev, pos + PCI_EXP_LNKCTL, &lnkctl);
	lnkctl &= ~(PCI_EXP_LNKCTL_ASPMC | PCI_EXP_LNKCTL_CLKREQ_EN);
	lnkctl |= (s->lnkctl & (PCI_EXP_LNKCTL_ASPMC |
				 PCI_EXP_LNKCTL_CLKREQ_EN));
	pci_write_config_word(pdev, pos + PCI_EXP_LNKCTL, lnkctl);

	link->aspm_enabled  = s->aspm_enabled;
	link->clkpm_enabled = s->clkpm_enabled;

	mutex_unlock(&aspm_lock);

	pci_dbg(pdev, "ASPM: 已恢复休眠前状态 lnkctl=0x%04x l1ss_ctl1=0x%08x\n",
		lnkctl, s->l1ss_ctl1);
}

/* ========== 系统级休眠/唤醒入口 ========== */

/**
 * pcie_aspm_suspend - 系统休眠前的ASPM处理
 * @pdev:  PCIe上游端口设备
 * @state: 目标电源管理状态（PM_EVENT_SUSPEND / PM_EVENT_HIBERNATE等）
 *
 * 根据目标休眠深度决定是否禁用ASPM：
 * - S1/S2 (Standby)：保持ASPM，仅关闭L1SS以减少延迟；
 * - S3 (Suspend to RAM)：禁用所有ASPM，由平台固件接管；
 * - S4 (Hibernate)：完全禁用ASPM，防止链路断开时状态丢失。
 *
 * 调用前必须确保：链路已完成所有传输，设备已进入D-state。
 *
 * 返回值：0 成功，负值 失败错误码。
 */
int pcie_aspm_suspend(struct pci_dev *pdev, pm_message_t state)
{
	struct pcie_link_state *link;
	u32 target_state;

	mutex_lock(&aspm_lock);

	link = pdev->link_state;
	if (!link) {
		mutex_unlock(&aspm_lock);
		return 0;
	}

	/*
	 * 保存当前ASPM配置到设备关联的休眠状态结构（由调用者持有）。
	 * 此处仅记录到内部link_state，实际寄存器快照由调用者通过
	 * pcie_aspm_save_state()完成。
	 */
	link->aspm_default = link->aspm_enabled;
	link->clkpm_default = link->clkpm_enabled;

	/*
	 * 根据目标睡眠深度选择ASPM策略：
	 * - S1/standby：可保留L0s/L1以节省功耗，但关闭L1SS避免额外延迟；
	 * - S3及以上：完全禁用ASPM，交由平台管理。
	 */
	if (state.event == PM_EVENT_SUSPEND) {
		/* S3: Suspend to RAM — 禁用所有ASPM */
		target_state = 0;
	} else if (state.event == PM_EVENT_HIBERNATE) {
		/* S4: Hibernate — 禁用所有ASPM */
		target_state = 0;
	} else {
		/* S1/runtime suspend：仅保留L0s和L1，关闭L1SS */
		target_state = link->aspm_enabled & (ASPM_STATE_L0S |
						     ASPM_STATE_L1);
	}

	pcie_config_aspm_link(link, target_state);

	/* 根据目标状态决定是否关闭时钟电源管理 */
	if (state.event == PM_EVENT_SUSPEND ||
	    state.event == PM_EVENT_HIBERNATE) {
		if (link->clkpm_enabled)
			pcie_clkpm_set(pdev, false);
	}

	mutex_unlock(&aspm_lock);

	pci_info(pdev, "ASPM: 休眠配置完成，目标状态=0x%02x (event=%d)\n",
		 target_state, state.event);
	return 0;
}

/**
 * pcie_aspm_resume - 系统唤醒后的ASPM恢复
 * @pdev: PCIe上游端口设备
 *
 * 在PCIe链路完成重新训练（link retraining）后调用。
 * 将ASPM恢复到休眠前的状态（link->aspm_default）。
 *
 * 注意：若BIOS在唤醒时已重新配置了ASPM，此函数会覆盖BIOS设置。
 * 如需尊重BIOS设置，需先读取当前寄存器值后再决策。
 */
void pcie_aspm_resume(struct pci_dev *pdev)
{
	struct pcie_link_state *link;

	mutex_lock(&aspm_lock);

	link = pdev->link_state;
	if (!link) {
		mutex_unlock(&aspm_lock);
		return;
	}

	/* 恢复到休眠前的ASPM状态 */
	pcie_config_aspm_link(link, link->aspm_default);

	/* 恢复时钟电源管理 */
	if (link->clkpm_default && link->clkpm_capable)
		pcie_clkpm_set(pdev, true);

	pci_info(pdev, "ASPM: 唤醒恢复完成，已恢复状态=0x%02x\n",
		 link->aspm_default);

	mutex_unlock(&aspm_lock);
}

/**
 * pcie_aspm_pm_state_change - 系统电源状态变化通知
 * @pdev:    PCIe上游端口设备
 * @suspend: true=进入休眠，false=从休眠唤醒
 *
 * 这是供PCI核心层在电源状态变化时调用的简化接口，
 * 内部根据方向调用 pcie_aspm_suspend() 或 pcie_aspm_resume()。
 */
void pcie_aspm_pm_state_change(struct pci_dev *pdev, bool suspend)
{
	if (suspend) {
		pm_message_t state = PMSG_SUSPEND;
		pcie_aspm_suspend(pdev, state);
	} else {
		pcie_aspm_resume(pdev);
	}
}

/* ========== ASPM使能状态查询 ========== */

/**
 * pcie_aspm_enabled - 检查设备当前是否有ASPM状态被使能
 * @pdev: PCIe设备
 *
 * 返回 true 表示至少有一种ASPM状态（L0s/L1/L1SS）被使能。
 */
bool pcie_aspm_enabled(struct pci_dev *pdev)
{
	struct pcie_link_state *link = pdev->link_state;

	if (!link)
		return false;
	return !!(link->aspm_enabled);
}

/**
 * pcie_aspm_powersave_config - 根据节能策略批量配置ASPM
 * @pdev:   PCIe上游端口设备
 * @enable: true=最大节能（使能所有可用ASPM），false=关闭ASPM
 *
 * 用于系统空闲节能场景，与休眠无关，但共用相同的配置路径。
 */
void pcie_aspm_powersave_config(struct pci_dev *pdev, bool enable)
{
	struct pcie_link_state *link;

	mutex_lock(&aspm_lock);

	link = pdev->link_state;
	if (!link) {
		mutex_unlock(&aspm_lock);
		return;
	}

	if (enable) {
		/* 使能所有硬件支持且策略允许的ASPM状态 */
		u32 capable = link->aspm_capable & ~link->aspm_disable;
		pcie_config_aspm_link(link, capable);
		if (link->clkpm_capable && !link->clkpm_disable)
			pcie_clkpm_set(pdev, true);
	} else {
		pcie_config_aspm_link(link, 0);
		pcie_clkpm_set(pdev, false);
	}

	mutex_unlock(&aspm_lock);
}

/* ========== 策略接口（sysfs/procfs用） ========== */

/**
 * pcie_aspm_get_policy - 获取当前ASPM策略掩码
 * @pdev:   PCIe设备
 * @policy: 输出参数，当前使能的ASPM状态掩码
 *
 * 返回 0 成功，-ENODEV 设备无ASPM支持。
 */
int pcie_aspm_get_policy(struct pci_dev *pdev, u32 *policy)
{
	struct pcie_link_state *link = pdev->link_state;

	if (!link)
		return -ENODEV;

	*policy = link->aspm_enabled;
	return 0;
}

/**
 * pcie_aspm_set_policy - 设置ASPM策略（管理员手动控制）
 * @pdev:   PCIe设备
 * @policy: 期望使能的ASPM状态掩码（ASPM_STATE_*）
 *
 * 只允许使能 aspm_capable 集合内的状态，
 * 被 aspm_disable 标记禁止的状态不会被强制使能。
 *
 * 返回 0 成功，-ENODEV 设备无ASPM支持，-EINVAL 策略值非法。
 */
int pcie_aspm_set_policy(struct pci_dev *pdev, u32 policy)
{
	struct pcie_link_state *link;

	if (policy & ~ASPM_STATE_ALL)
		return -EINVAL;

	mutex_lock(&aspm_lock);

	link = pdev->link_state;
	if (!link) {
		mutex_unlock(&aspm_lock);
		return -ENODEV;
	}

	/* 过滤掉硬件不支持或被策略禁止的状态 */
	policy &= link->aspm_capable;
	policy &= ~link->aspm_disable;

	pcie_config_aspm_link(link, policy);

	mutex_unlock(&aspm_lock);

	pci_info(pdev, "ASPM: 策略已更新为 0x%02x\n", policy);
	return 0;
}

/* ========== 初始化与清理 ========== */

/**
 * pcie_aspm_init_link_state - 初始化PCIe链路的ASPM状态结构
 * @pdev: PCIe上游端口设备（Root Port或Switch上游端口）
 *
 * 在设备枚举时调用，分配并初始化 pcie_link_state 结构，
 * 检测链路两端的ASPM能力，协商可用状态集合，
 * 并根据系统ASPM策略进行初始配置。
 */
void pcie_aspm_init_link_state(struct pci_dev *pdev)
{
	struct pcie_link_state *link;
	u32 lnkcap, lnkcap2;
	int pos;

	if (!pci_is_pcie(pdev))
		return;

	/* 仅处理Root Port和Switch的上游端口 */
	if (pci_pcie_type(pdev) != PCI_EXP_TYPE_ROOT_PORT &&
	    pci_pcie_type(pdev) != PCI_EXP_TYPE_UPSTREAM)
		return;

	pos = pci_find_capability(pdev, PCI_CAP_ID_EXP);
	if (!pos)
		return;

	link = kzalloc(sizeof(*link), GFP_KERNEL);
	if (!link)
		return;

	link->pdev = pdev;
	INIT_LIST_HEAD(&link->children);
	INIT_LIST_HEAD(&link->link);

	/* 读取链路能力寄存器 */
	pci_read_config_dword(pdev, pos + PCI_EXP_LNKCAP, &lnkcap);
	pci_read_config_dword(pdev, pos + PCI_EXP_LNKCAP2, &lnkcap2);

	/* 解析L0s/L1延迟 */
	link->latency_up.l0s = aspm_calc_l0s_latency(
		(lnkcap >> PCI_EXP_LNKCAP_L0SEL_SHIFT) & 0x7);
	link->latency_up.l1  = aspm_calc_l1_latency(
		(lnkcap >> PCI_EXP_LNKCAP_L1EL_SHIFT) & 0x7);

	/* 确定硬件支持的ASPM状态 */
	link->aspm_support = 0;
	if (lnkcap & PCI_EXP_LNKCAP_ASPM_L0S)
		link->aspm_support |= ASPM_STATE_L0S;
	if (lnkcap & PCI_EXP_LNKCAP_ASPM_L1)
		link->aspm_support |= ASPM_STATE_L1;

	/* 查找L1SS能力结构 */
	link->l1ss_cap_ptr = pci_find_ext_capability(pdev,
						      PCI_EXT_CAP_ID_L1SS);
	if (link->l1ss_cap_ptr && pcie_aspm_l1ss_capable(link))
		link->aspm_support |= ASPM_STATE_L1SS;

	link->aspm_capable = link->aspm_support;

	/* 检测时钟电源管理能力 */
	link->clkpm_capable = pcie_clkpm_capable(pdev);

	pdev->link_state = link;

	mutex_lock(&aspm_lock);
	list_add(&link->link, &link_list);
	mutex_unlock(&aspm_lock);

	pci_dbg(pdev, "ASPM: 初始化完成，支持状态=0x%02x clkpm=%d\n",
		link->aspm_support, link->clkpm_capable);
}

/**
 * pcie_aspm_exit_link_state - 释放PCIe链路ASPM状态结构
 * @pdev: PCIe上游端口设备
 *
 * 在设备移除时调用，从全局链表移除并释放 pcie_link_state。
 */
void pcie_aspm_exit_link_state(struct pci_dev *pdev)
{
	struct pcie_link_state *link;

	mutex_lock(&aspm_lock);
	link = pdev->link_state;
	if (link) {
		list_del(&link->link);
		pdev->link_state = NULL;
		kfree(link);
	}
	mutex_unlock(&aspm_lock);
}
