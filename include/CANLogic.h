#pragma once
#include <CANLibrary.h>
#include <CanObj/CanBlockInfo.hpp>
#include <CanObj/CanBlockCfg.hpp>
#include "CanObj/CanLight.hpp"
#include "CANFunc.h"
#include <DrakePinD.hpp>

extern FDCAN_HandleTypeDef hfdcan1;
extern bool HAL_CAN_Send(can_object_id_t id, uint8_t *data, uint8_t length);

namespace CANLib
{
	static constexpr uint8_t CFG_CANObjectsCount = 10;
	
	DrakePinD can_rs({GPIOA, GPIO_PIN_15}, DrakePin::OutputOpenDrain, DrakePin::High);
	
	CANManager<CFG_CANObjectsCount> can_manager(&HAL_CAN_Send, &HAL_GetTick, &OnInterruptCtrl);
	
	CanBlockInfo obj_block_info(OnStaticInfoReq, OnDynamicInfoReq);
	CanBlockCfg obj_block_cfg(OnCfgSaveReset, block_cfg_table, block_cfg_table_count);
	
	CanLight obj_side_beam(Outputs::LIGHT_SIDEBEAM);
	CanLight obj_low_brake_beam(Outputs::LIGHT_LOW_BRAKE_BEAM);
	CanLight obj_high_reverse_beam(Outputs::LIGHT_HIGH_REVERSE_BEAM);
	CanLight obj_left_indicator(Outputs::LIGHT_LEFT_INDICATOR);
	CanLight obj_right_indicator(Outputs::LIGHT_RIGHT_INDICATOR);
	CanLight obj_hazard_beam(Outputs::LIGHT_HAZARD_BEAM);
	CanLight obj_custom_beam(Outputs::LIGHT_CUSTOM_BEAM);
	//CANObject<uint8_t,  1> obj_led_control();			// Управление WS2812
	
	
	void CAN_Enable()
	{
		HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING, 0);
		HAL_FDCAN_Start(&hfdcan1);
		
		can_rs.Off();
		
		return;
	}
	
	void CAN_Disable()
	{
		HAL_FDCAN_DeactivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING);
		HAL_FDCAN_Stop(&hfdcan1);
		
		can_rs.On();
		
		return;
	}
	
	inline void Setup()
	{
		can_rs.Init();

		uint16_t CAN_BASE_ID = 0x01C0;

		can_manager.AddObject(CAN_BASE_ID +  0, obj_block_info);
		can_manager.AddObject(CAN_BASE_ID +  1, obj_block_cfg);
		can_manager.AddObject(CAN_BASE_ID +  4, obj_side_beam);
		can_manager.AddObject(CAN_BASE_ID +  5, obj_low_brake_beam);
		can_manager.AddObject(CAN_BASE_ID +  6, obj_high_reverse_beam);
		can_manager.AddObject(CAN_BASE_ID +  7, obj_left_indicator);
		can_manager.AddObject(CAN_BASE_ID +  8, obj_right_indicator);
		can_manager.AddObject(CAN_BASE_ID +  9, obj_hazard_beam);
		can_manager.AddObject(CAN_BASE_ID + 10, obj_custom_beam);
		//can_manager.AddObject(CAN_BASE_ID + 11, obj_led_control);
		
		CAN_Enable();
		
		return;
	}

	inline void Loop(uint32_t &current_time)
	{
		can_manager.Processing();
		
		current_time = HAL_GetTick();
		return;
	}
}

ICanBlockInfo &ICanBlockInfoObj = CANLib::obj_block_info;
