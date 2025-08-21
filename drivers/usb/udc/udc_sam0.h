/*
 * SPDX-FileCopyrightText: Copyright Google LLC.
 * SPDX-FileCopyrightText: Copyright Nordic Semiconductor ASA
 * SPDX-FileCopyrightText: Copyright (c) 2026 Microchip Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_USB_UDC_UDC_SAM0_H_
#define ZEPHYR_DRIVERS_USB_UDC_UDC_SAM0_H_

/*
 * Atmel ASF compatibility for the SAM0 UDC driver.
 *
 * udc_sam0.c is written against the Microchip device family pack register
 * definitions. ASF describes the same register layout with bit-field unions
 * and different type, member and single-bit mask names. This header maps the
 * Microchip names used by the driver onto the ASF ones and provides the ASF
 * platform clock and pad calibration handling.
 *
 * Bit positions, multi-bit masks and field macros (USB_QOSCTRL_CQOS_Msk,
 * USB_DEVICE_EPCFG_EPTYPE0(), USB_PADCAL_TRIM(), ...) have the same names in
 * both HALs and need no mapping. Every other register or mask the driver uses
 * must be mapped here.
 */

#if !defined(CONFIG_ASF)
#error "udc_sam0.h is only for SoCs using Atmel ASF"
#endif

#include <errno.h>
#include <stdint.h>

#include <soc.h>
#include <zephyr/toolchain.h>

#define DT_DRV_COMPAT       atmel_sam0_usb
#define UDC_SAM0_LOG_MODULE udc_sam0

/* Register block types */
typedef UsbDevice usb_device_registers_t;
typedef UsbDeviceEndpoint usb_device_endpoint_registers_t;

/* Controller registers */
#define USB_CTRLA       CTRLA.reg
#define USB_SYNCBUSY    SYNCBUSY.reg
#define USB_QOSCTRL     QOSCTRL.reg
#define USB_CTRLB       CTRLB.reg
#define USB_DADD        DADD.reg
#define USB_INTENSET    INTENSET.reg
#define USB_INTFLAG     INTFLAG.reg
#define USB_EPINTSMRY   EPINTSMRY.reg
#define USB_DESCADD     DESCADD.reg
#define USB_PADCAL      PADCAL.reg
#define DEVICE_ENDPOINT DeviceEndpoint

/* Endpoint registers */
#define USB_EPCFG       EPCFG.reg
#define USB_EPSTATUSCLR EPSTATUSCLR.reg
#define USB_EPSTATUSSET EPSTATUSSET.reg
#define USB_EPSTATUS    EPSTATUS.reg
#define USB_EPINTFLAG   EPINTFLAG.reg
#define USB_EPINTENCLR  EPINTENCLR.reg
#define USB_EPINTENSET  EPINTENSET.reg

/* Single-bit masks */
#define USB_CTRLA_SWRST_Msk                  USB_CTRLA_SWRST
#define USB_CTRLA_ENABLE_Msk                 USB_CTRLA_ENABLE
#define USB_CTRLA_RUNSTDBY_Msk               USB_CTRLA_RUNSTDBY
#define USB_DEVICE_CTRLB_DETACH_Msk          USB_DEVICE_CTRLB_DETACH
#define USB_DEVICE_CTRLB_UPRSM_Msk           USB_DEVICE_CTRLB_UPRSM
#define USB_DEVICE_DADD_ADDEN_Msk            USB_DEVICE_DADD_ADDEN
#define USB_DEVICE_INTFLAG_SUSPEND_Msk       USB_DEVICE_INTFLAG_SUSPEND
#define USB_DEVICE_INTFLAG_SOF_Msk           USB_DEVICE_INTFLAG_SOF
#define USB_DEVICE_INTFLAG_EORST_Msk         USB_DEVICE_INTFLAG_EORST
#define USB_DEVICE_INTFLAG_EORSM_Msk         USB_DEVICE_INTFLAG_EORSM
#define USB_DEVICE_INTFLAG_RAMACER_Msk       USB_DEVICE_INTFLAG_RAMACER
#define USB_DEVICE_EPINTFLAG_TRCPT0_Msk      USB_DEVICE_EPINTFLAG_TRCPT0
#define USB_DEVICE_EPINTFLAG_TRCPT1_Msk      USB_DEVICE_EPINTFLAG_TRCPT1
#define USB_DEVICE_EPINTFLAG_RXSTP_Msk       USB_DEVICE_EPINTFLAG_RXSTP
#define USB_DEVICE_EPSTATUS_BK0RDY_Msk       USB_DEVICE_EPSTATUS_BK0RDY
#define USB_DEVICE_EPSTATUS_BK1RDY_Msk       USB_DEVICE_EPSTATUS_BK1RDY
#define USB_DEVICE_EPSTATUSSET_BK0RDY_Msk    USB_DEVICE_EPSTATUSSET_BK0RDY
#define USB_DEVICE_EPSTATUSSET_BK1RDY_Msk    USB_DEVICE_EPSTATUSSET_BK1RDY
#define USB_DEVICE_EPSTATUSSET_STALLRQ0_Msk  USB_DEVICE_EPSTATUSSET_STALLRQ0
#define USB_DEVICE_EPSTATUSSET_STALLRQ1_Msk  USB_DEVICE_EPSTATUSSET_STALLRQ1
#define USB_DEVICE_EPSTATUSCLR_BK0RDY_Msk    USB_DEVICE_EPSTATUSCLR_BK0RDY
#define USB_DEVICE_EPSTATUSCLR_BK1RDY_Msk    USB_DEVICE_EPSTATUSCLR_BK1RDY
#define USB_DEVICE_EPSTATUSCLR_STALLRQ0_Msk  USB_DEVICE_EPSTATUSCLR_STALLRQ0
#define USB_DEVICE_EPSTATUSCLR_STALLRQ1_Msk  USB_DEVICE_EPSTATUSCLR_STALLRQ1
#define USB_DEVICE_EPSTATUSCLR_DTGLIN_Msk    USB_DEVICE_EPSTATUSCLR_DTGLIN
#define USB_DEVICE_EPSTATUSCLR_DTGLOUT_Msk   USB_DEVICE_EPSTATUSCLR_DTGLOUT

/* Platform specific clock and pad calibration handling */

struct sam0_platform_config {
	uint8_t unused;
};

/* Nothing to take from devicetree, the ASF path uses fixed SoC resources */
#define UDC_SAM0_PLATFORM_DATA_DEFINE(n)
#define UDC_SAM0_PLATFORM_CONFIG(n)

static inline int sam0_platform_clock_enable(const struct sam0_platform_config *platform)
{
	ARG_UNUSED(platform);
#ifdef MCLK
	/* Enable the clock in MCLK */
	MCLK->APBBMASK.bit.USB_ = 1;

	/* Enable the GCLK - use 48 MHz source */
	GCLK->PCHCTRL[USB_GCLK_ID].reg = GCLK_PCHCTRL_GEN(2) | GCLK_PCHCTRL_CHEN;

	while (GCLK->SYNCBUSY.reg) {
	}
#else
	/* Enable the clock in PM */
	PM->APBBMASK.bit.USB_ = 1;

	/* Enable the GCLK */
	GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_USB | GCLK_CLKCTRL_GEN_GCLK0 |
			    GCLK_CLKCTRL_CLKEN;

	while (GCLK->STATUS.bit.SYNCBUSY) {
	}
#endif

	return 0;
}

static inline int sam0_platform_clock_disable(const struct sam0_platform_config *platform)
{
	ARG_UNUSED(platform);
#ifdef MCLK
	/* Disable 48 MHz clock source in GCLK */
	GCLK->PCHCTRL[USB_GCLK_ID].reg = 0;

	/* Disable the clock in MCLK */
	MCLK->APBBMASK.bit.USB_ = 0;

	while (GCLK->SYNCBUSY.reg) {
	}
#else
	/* Disable clock source in GCLK */
	GCLK->CLKCTRL.reg = 0;

	/* Disable the clock in PM */
	PM->APBBMASK.bit.USB_ = 0;

	while (GCLK->STATUS.bit.SYNCBUSY) {
	}
#endif

	return 0;
}

static inline int sam0_platform_load_padcal(usb_device_registers_t *base,
					    const struct sam0_platform_config *platform)
{
	ARG_UNUSED(platform);
	uint32_t padcal;
	uint32_t pad_transn;
	uint32_t pad_transp;
	uint32_t pad_trim;

#ifdef USB_FUSES_TRANSN_ADDR
	pad_transn = *(uint32_t *)USB_FUSES_TRANSN_ADDR;
#else
#define NVM_USB_PAD_TRANSN_POS 45
#define NVM_USB_PAD_TRANSN_SIZE 5
	pad_transn = (*((uint32_t *)(NVMCTRL_OTP4) +
			(NVM_USB_PAD_TRANSN_POS / 32)) >>
		      (NVM_USB_PAD_TRANSN_POS % 32)) &
		     ((1 << NVM_USB_PAD_TRANSN_SIZE) - 1);

	if (pad_transn == 0x1F) {
		pad_transn = 5U;
	}
#endif

#ifdef USB_FUSES_TRANSP_ADDR
	pad_transp = *(uint32_t *)USB_FUSES_TRANSP_ADDR;
#else
#define NVM_USB_PAD_TRANSP_POS 50
#define NVM_USB_PAD_TRANSP_SIZE 5
	pad_transp = (*((uint32_t *)(NVMCTRL_OTP4) +
			(NVM_USB_PAD_TRANSP_POS / 32)) >>
		      (NVM_USB_PAD_TRANSP_POS % 32)) &
		     ((1 << NVM_USB_PAD_TRANSP_SIZE) - 1);

	if (pad_transp == 0x1F) {
		pad_transp = 29U;
	}
#endif

#ifdef USB_FUSES_TRIM_ADDR
	pad_trim = *(uint32_t *)USB_FUSES_TRIM_ADDR;
#else
#define NVM_USB_PAD_TRIM_POS 55
#define NVM_USB_PAD_TRIM_SIZE 3
	pad_trim = (*((uint32_t *)(NVMCTRL_OTP4) +
		      (NVM_USB_PAD_TRIM_POS / 32)) >>
		    (NVM_USB_PAD_TRIM_POS % 32)) &
		   ((1 << NVM_USB_PAD_TRIM_SIZE) - 1);

	if (pad_trim == 0x7) {
		pad_trim = 3U;
	}
#endif

	padcal = USB_PADCAL_TRANSN(pad_transn) | USB_PADCAL_TRANSP(pad_transp) |
		 USB_PADCAL_TRIM(pad_trim);
	base->USB_PADCAL = padcal;

	return 0;
}

#endif /* ZEPHYR_DRIVERS_USB_UDC_UDC_SAM0_H_ */
