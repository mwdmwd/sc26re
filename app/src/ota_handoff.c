/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <soc.h>

#include "ota.h"

enum
{
	OTA_DMA_STOP_TIMEOUT_US = 100000,
	OTA_ECB_STOP_WAIT_US = 20,
};

/* IRQs are masked and some of Zephyr's peripherals may already be stopped.
 * If a device cannot release its DMA buffer, reboot the still-intact image. */
static void wait_for_register(const volatile uint32_t *reg, uint32_t value)
{
	if(!WAIT_FOR(*reg == value, OTA_DMA_STOP_TIMEOUT_US, k_busy_wait(1)))
	{
		NVIC_SystemReset();
	}
}

static void stop_dma(volatile uint32_t *task, volatile uint32_t *event)
{
	*event = 0;
	*task = 1;
	wait_for_register(event, 1);
}

/* For peripherals whose drivers clear the stop event before starting and
 * whose STOP task does not re-raise it once stopped, avoid clearing an
 * already-set event so a pre-ISR stop cannot time out. */
static void stop_dma_if_clear(volatile uint32_t *task, const volatile uint32_t *event)
{
	if(!*event)
	{
		*task = 1;
		wait_for_register(event, 1);
	}
}

static void stop_uarte(NRF_UARTE_Type *uart)
{
	if(uart->ENABLE != UARTE_ENABLE_ENABLE_Enabled)
	{
		return;
	}
	uart->SHORTS = 0;
	/* Zephyr's polled/IRQ receiver leaves RXSTARTED set while receiving.
	 * Its asynchronous receiver arms RXTO for the lifetime of a transfer. */
	if(uart->EVENTS_RXSTARTED || (uart->INTENSET & UARTE_INTENSET_RXTO_Msk))
	{
		stop_dma(&uart->TASKS_STOPRX, &uart->EVENTS_RXTO);
	}
	stop_dma_if_clear(&uart->TASKS_STOPTX, &uart->EVENTS_TXSTOPPED);
	uart->ENABLE = UARTE_ENABLE_ENABLE_Disabled;
}

static void stop_twim(NRF_TWIM_Type *twim)
{
	if(twim->ENABLE != TWIM_ENABLE_ENABLE_Enabled)
	{
		return;
	}
	/* nrfx arms shortcuts/interrupts before START and disarms them when
	 * the transfer completes. A suspended bus needs RESUME before STOP. */
	uint32_t armed = twim->SHORTS | twim->INTENSET;
	twim->SHORTS = 0;
	if(armed && !twim->EVENTS_STOPPED)
	{
		twim->TASKS_RESUME = 1;
		twim->TASKS_STOP = 1;
		wait_for_register(&twim->EVENTS_STOPPED, 1);
	}
	twim->ENABLE = TWIM_ENABLE_ENABLE_Disabled;
}

static void stop_spim(NRF_SPIM_Type *spi)
{
	if(spi->ENABLE == SPIM_ENABLE_ENABLE_Enabled)
	{
		spi->SHORTS = 0;
		stop_dma(&spi->TASKS_STOP, &spi->EVENTS_STOPPED);
		spi->ENABLE = SPIM_ENABLE_ENABLE_Disabled;
	}
}

void ota_quiesce_peripherals(enum ota_transport transport)
{
	/* Include zero-latency IRQs and hardware-triggered DMA starts. */
	__disable_irq();
	NRF_PPI->CHENCLR = UINT32_MAX;
	__DSB();

	NRF_RADIO->INTENCLR = UINT32_MAX;
	NRF_RADIO->SHORTS = 0;
	uint32_t radio_state = NRF_RADIO->STATE;
	if(radio_state != RADIO_STATE_STATE_Disabled &&
	   radio_state != RADIO_STATE_STATE_RxDisable &&
	   radio_state != RADIO_STATE_STATE_TxDisable)
	{
		NRF_RADIO->TASKS_DISABLE = 1;
	}
	wait_for_register(&NRF_RADIO->STATE, RADIO_STATE_STATE_Disabled);

#if CONFIG_BT_LL_SW_SPLIT
	/* CCM and AAR share a peripheral. A USB handoff can interrupt BLE. */
	if(NRF_CCM->ENABLE == CCM_ENABLE_ENABLE_Enabled)
	{
		NRF_CCM->SHORTS = 0;
		NRF_CCM->TASKS_STOP = 1;
		NRF_CCM->ENABLE = CCM_ENABLE_ENABLE_Disabled;
	}
	else if(NRF_AAR->ENABLE == AAR_ENABLE_ENABLE_Enabled)
	{
		NRF_AAR->TASKS_STOP = 1;
		NRF_AAR->ENABLE = AAR_ENABLE_ENABLE_Disabled;
	}
	/* An AES-128 ECB block takes 7.2 μs on nRF52833, and STOPECB does not
	 * raise ERRORECB if ECB is already idle (e.g. after isr_ecb() leaves
	 * ECBDATAPTR set). Stop it and wait out a full block directly. */
	NRF_ECB->INTENCLR = UINT32_MAX;
	NRF_ECB->TASKS_STOPECB = 1;
	k_busy_wait(OTA_ECB_STOP_WAIT_US);
#endif

#if CONFIG_UDC_NRF
	if(NRF_USBD->ENABLE == USBD_ENABLE_ENABLE_Enabled)
	{
		/* The application has already waited for the UDC's DMA channel. */
		NRF_USBD->INTENCLR = UINT32_MAX;
		NRF_USBD->SHORTS = 0;
		if(transport == OTA_TRANSPORT_ESB)
		{
			NRF_USBD->USBPULLUP = USBD_USBPULLUP_CONNECT_Disabled;
			NRF_USBD->ENABLE = USBD_ENABLE_ENABLE_Disabled;
			wait_for_register(&NRF_USBD->ENABLE, USBD_ENABLE_ENABLE_Disabled);
		}
	}
#else
	ARG_UNUSED(transport);
#endif

	stop_uarte(NRF_UARTE0);
	stop_uarte(NRF_UARTE1);
	stop_twim(NRF_TWIM0);
	stop_twim(NRF_TWIM1);
	stop_spim(NRF_SPIM0);
	stop_spim(NRF_SPIM1);
	stop_spim(NRF_SPIM2);
	stop_spim(NRF_SPIM3);
	if(NRF_SAADC->ENABLE == SAADC_ENABLE_ENABLE_Enabled)
	{
		stop_dma(&NRF_SAADC->TASKS_STOP, &NRF_SAADC->EVENTS_STOPPED);
		NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Disabled;
	}
	if(NRF_I2S->ENABLE == I2S_ENABLE_ENABLE_Enabled)
	{
		stop_dma_if_clear(&NRF_I2S->TASKS_STOP, &NRF_I2S->EVENTS_STOPPED);
		NRF_I2S->ENABLE = I2S_ENABLE_ENABLE_Disabled;
	}
	if(NRF_PDM->ENABLE == PDM_ENABLE_ENABLE_Enabled)
	{
		if(NRF_PDM->SAMPLE.MAXCNT)
		{
			stop_dma_if_clear(&NRF_PDM->TASKS_STOP, &NRF_PDM->EVENTS_STOPPED);
		}
		NRF_PDM->ENABLE = PDM_ENABLE_ENABLE_Disabled;
	}
	/* PWM only reads sequence data. Disabling it also releases the LED pins. */
	NRF_PWM0->ENABLE = PWM_ENABLE_ENABLE_Disabled;
	NRF_PWM1->ENABLE = PWM_ENABLE_ENABLE_Disabled;
	NRF_PWM2->ENABLE = PWM_ENABLE_ENABLE_Disabled;
	NRF_PWM3->ENABLE = PWM_ENABLE_ENABLE_Disabled;
	__DSB();
}
