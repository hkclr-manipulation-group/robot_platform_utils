#include "cuarm_message_handler.h"
#include "cuarm_wire_codec.h"

#include "time_utils.h"

#include <iostream>
// #include <stdexcept>

// #include <typeinfo>
// #include <stdio.h>
// #include <inttypes.h>
// #include <unistd.h>		   // Needed for sysconf(int name);

/* gettimeofday() does not appear on linux without this. */
// #define _BSD_SOURCE
int CuarmMessageHandler::get_next_data_index(char* receive_buffer, int index){
    while (receive_buffer[index] && receive_buffer[index] != '#') 
        index ++; 
    return receive_buffer[index] ? index + 1 : index;
}

void CuarmMessageHandler::pack_panel_command(PanelCommand* panel, char* send_buffer, int buffer_size){
    cuarm_wire::validate_dimensions(*panel);
    cuarm_wire::Writer writer(send_buffer, buffer_size);
    writer.append("%ld#", panel->send_timestamp);
    writer.append("%u#", panel->sequence_id);
    writer.append("%d#", (int)panel->connection_state);
    writer.append("%d#", (int)panel->need_setting_update);
    writer.append("%d#", (int)panel->simulation);
    writer.append("%d#", (int)panel->motion_type);
    writer.append("%d#", (int)panel->task_orien_type);
    writer.append("%d#", (int)panel->reset_control_mem);
    
    writer.append("%d#", (int)panel->target_type);
    writer.append("%d#", (int)panel->actuator_mode);
    writer.append("%d#", (int)panel->interpolation_type);
    writer.append("%f#", panel->interpolation_speed_ratio);
    writer.append("%f#", panel->InterpolationAccTime);
    writer.append("%f#", panel->InterpolationConstVelTime);
    writer.append("%f#", panel->NoneInterpolationSaturationRatio);
    writer.append("%d#", (int)panel->reset_interpolation);
    writer.append("%d#", (int)panel->control_algorithm);
    writer.append("%d#", (int)panel->enable_recording);
    writer.append("%d#", (int)panel->playback_cmd);

    //Arm related
    writer.append("%d#", (int)panel->arm_target_mode);
    writer.append("%hhd#", panel->ArmSize);
    for (int arm_i = 0; arm_i < panel->ArmSize; arm_i++){
        writer.append("%hhd#", panel->JointSize[arm_i]);
        writer.append("%s#", panel->RobotName[arm_i]);
        for (int i = 0; i < panel->JointSize[arm_i]; ++ i){
            writer.append("%d#", (int)panel->enable_joint[arm_i][i]);
        }
        for (int i = 0; i < panel->JointSize[arm_i]; ++ i){
            writer.append("%e#", panel->MotorCmd[arm_i][i]);
        }
        for (int i = 0; i < panel->JointSize[arm_i]; ++ i){
            writer.append("%e#", panel->JointCmd[arm_i][i]);
        }
        for (int i = 0; i <6; ++ i){
            writer.append("%e#", panel->TaskCmd[arm_i][i]);
        }
    }

    writer.append("%hhd#", panel->ArmWaypointSize);
    writer.append("%f#", panel->ArmWaypointDt);
    for (int point_i =0; point_i < panel->ArmWaypointSize; point_i++){
        for (int arm_i = 0; arm_i < panel->ArmSize; arm_i++){
            for (int i =0; i < panel->JointSize[arm_i]; i++){
                writer.append("%f#", panel->ArmWaypointCmd[point_i][arm_i][i]);
            }
        }
        writer.append("%e#", panel->ArmWaypointInterpolationTime[point_i]);
        writer.append("%e#", panel->ArmWaypointInterpolationSpeedRatio[point_i]);
    }

    //Gripper related
    writer.append("%hhd#", panel->GripperSize);
    for (int gri_i = 0; gri_i < panel->GripperSize; gri_i++){
        writer.append("%hhd#", panel->GripperJointSize[gri_i]);
        for (int i = 0; i < panel->GripperJointSize[gri_i]; ++ i){
            writer.append("%e#", panel->GripperJointCmd[gri_i][i]);
        }
        writer.append("%hu#", panel->GripperSpeed[gri_i]);
        writer.append("%hu#", panel->GripperForce[gri_i]);
        writer.append("%u#", panel->GripperCommandId[gri_i]);
    }

    //Config setting
    for (int arm_i = 0; arm_i < panel->ArmSize; arm_i++){
        writer.append("%e#", panel->tool_offset[arm_i][0]);
        writer.append("%e#", panel->tool_offset[arm_i][1]);
        writer.append("%e#", panel->tool_offset[arm_i][2]);
    }
    for (int arm_i = 0; arm_i < panel->ArmSize; arm_i++){
        for (int i = 0; i < panel->JointSize[arm_i]; ++ i){
            writer.append("%e#", panel->arm_soft_limit_position[arm_i][i][0]);
            writer.append("%e#", panel->arm_soft_limit_position[arm_i][i][1]);
        }
        for (int i = 0; i < panel->JointSize[arm_i]; ++ i){
            writer.append("%e#", panel->arm_soft_limit_velocity[arm_i][i][0]);
            writer.append("%e#", panel->arm_soft_limit_velocity[arm_i][i][1]);
        }
    }
    for (int gri_i = 0; gri_i < panel->GripperSize; gri_i++){
        for (int i = 0; i < panel->GripperJointSize[gri_i]; ++ i){
            writer.append("%e#", panel->gripper_soft_limit_position[gri_i][i][0]);
            writer.append("%e#", panel->gripper_soft_limit_position[gri_i][i][1]);
        }
    }
}

void CuarmMessageHandler::unpack_panel_command(PanelCommand* panel, char* receive_buffer){
    // Legacy API requires a NUL-terminated string; UDP uses the length-aware API below.
    if (!unpack_panel_command_checked(panel, receive_buffer, std::strlen(receive_buffer)))
        throw cuarm_wire::InvalidPacket("Invalid UDP panel_command");
}

bool CuarmMessageHandler::unpack_panel_command_checked(PanelCommand* output, const char* receive_buffer, size_t length){
    if (!output || !receive_buffer) return false;
    try {
        PanelCommand temporary{};
        auto* panel = &temporary;
        cuarm_wire::Reader reader(receive_buffer, length);

        reader.read(panel->send_timestamp);
        reader.read(panel->sequence_id);
        reader.read(panel->connection_state);
        reader.read(panel->need_setting_update);
        reader.read(panel->simulation);
        reader.read(panel->motion_type);
        reader.read(panel->task_orien_type);
        reader.read(panel->reset_control_mem);
        reader.read(panel->target_type);
        reader.read(panel->actuator_mode);
        reader.read(panel->interpolation_type);

        reader.read(panel->interpolation_speed_ratio);
        reader.read(panel->InterpolationAccTime);
        reader.read(panel->InterpolationConstVelTime);
        reader.read(panel->NoneInterpolationSaturationRatio);
        reader.read(panel->reset_interpolation);
        reader.read(panel->control_algorithm);
        reader.read(panel->enable_recording);
        reader.read(panel->playback_cmd);

        //Arm related
        reader.read(panel->arm_target_mode);
        reader.read(panel->ArmSize);
        cuarm_wire::require_count(panel->ArmSize, MAX_ARM_SIZE);
        for (int arm_i = 0; arm_i < panel->ArmSize; arm_i++){
            reader.read(panel->JointSize[arm_i]);
            cuarm_wire::require_count(panel->JointSize[arm_i], MAX_JOINT_SIZE);
            reader.read(panel->RobotName[arm_i]);
            for (int i = 0; i < panel->JointSize[arm_i]; ++ i) {
                reader.read(panel->enable_joint[arm_i][i]);
            }
            for (int i = 0; i < panel->JointSize[arm_i]; ++ i) {
                reader.read(panel->MotorCmd[arm_i][i]);
            }
            for (int i = 0; i < panel->JointSize[arm_i]; ++ i) {
                reader.read(panel->JointCmd[arm_i][i]);
            }
            for (int i = 0; i < 6; ++ i) {
                reader.read(panel->TaskCmd[arm_i][i]);
            }
        }

        //Path related
        reader.read(panel->ArmWaypointSize);
        cuarm_wire::require_count(panel->ArmWaypointSize, MAX_WAYPOINTS);
        reader.read(panel->ArmWaypointDt);
        for (int point_i = 0; point_i < panel->ArmWaypointSize; point_i++){
            for (int arm_i = 0; arm_i < panel->ArmSize; arm_i++){
                for (int i = 0; i < panel->JointSize[arm_i]; ++ i) {
                    reader.read(panel->ArmWaypointCmd[point_i][arm_i][i]);
                }
            }
            reader.read(panel->ArmWaypointInterpolationTime[point_i]);
            reader.read(panel->ArmWaypointInterpolationSpeedRatio[point_i]);
        }

        //Gripper related
        reader.read(panel->GripperSize);
        cuarm_wire::require_count(panel->GripperSize, MAX_ARM_SIZE);
        for (int gri_i = 0; gri_i < panel->GripperSize; gri_i++){
            reader.read(panel->GripperJointSize[gri_i]);
            cuarm_wire::require_count(panel->GripperJointSize[gri_i], MAX_JOINT_SIZE);
            for (int i = 0; i < panel->GripperJointSize[gri_i]; ++ i) {
                reader.read(panel->GripperJointCmd[gri_i][i]);
            }
            reader.read(panel->GripperSpeed[gri_i]);
            reader.read(panel->GripperForce[gri_i]);
            reader.read(panel->GripperCommandId[gri_i]);
        }

        //Config setting
        for (int arm_i = 0; arm_i < panel->ArmSize; arm_i++){
            reader.read(panel->tool_offset[arm_i][0]);
            reader.read(panel->tool_offset[arm_i][1]);
            reader.read(panel->tool_offset[arm_i][2]);
        }
        for (int arm_i = 0; arm_i < panel->ArmSize; arm_i++){
            for (int i = 0; i < panel->JointSize[arm_i]; ++ i){
                reader.read(panel->arm_soft_limit_position[arm_i][i][0]);
                reader.read(panel->arm_soft_limit_position[arm_i][i][1]);
            }
            for (int i = 0; i < panel->JointSize[arm_i]; ++ i){
                reader.read(panel->arm_soft_limit_velocity[arm_i][i][0]);
                reader.read(panel->arm_soft_limit_velocity[arm_i][i][1]);
            }
        }
        for (int gri_i = 0; gri_i < panel->GripperSize; gri_i++){
            for (int i = 0; i < panel->GripperJointSize[gri_i]; ++ i){
                reader.read(panel->gripper_soft_limit_position[gri_i][i][0]);
                reader.read(panel->gripper_soft_limit_position[gri_i][i][1]);
            }
        }
        reader.finish();
        *output = temporary;
        return true;
    } catch (const cuarm_wire::InvalidPacket&) {
        return false;
    }
}

void CuarmMessageHandler::pack_panel_state(PanelState* state, char* send_buffer, int buffer_size){
    memset(send_buffer, 0, buffer_size);
    sprintf(send_buffer, "%d#", (int)state->state);
    
    //Arm
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", state->ArmSize);
    for (int arm_i = 0; arm_i < (int)state->ArmSize; arm_i++){
        sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", state->JointSize[arm_i]);
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int joint_i = 0; joint_i < (int)state->JointSize[arm_i]; joint_i++){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->JointPos[arm_i][joint_i]);
        }
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int joint_i = 0; joint_i < (int)state->JointSize[arm_i]; joint_i++){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->JointVel[arm_i][joint_i]);
        }
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int joint_i = 0; joint_i < (int)state->JointSize[arm_i]; joint_i++){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->JointTor[arm_i][joint_i]);
        }
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int i = 0; i < 7; i++){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->EEPose[arm_i][i]);
        }
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int i = 0; i < 7; i++){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->ToolPose[arm_i][i]);
        }
    }

    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int joint_i = 0; joint_i < (int)state->JointSize[arm_i]; joint_i++){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->interpolated_target[arm_i][joint_i]);
        }
    }

    //Gripper
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", state->GripperSize);
    if (state->GripperSize > 0){
        for (int gripper_i = 0; gripper_i < (int)state->GripperSize; gripper_i++){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", state->GripperJointSize[gripper_i]);
        }
        for (int gripper_i = 0; gripper_i < state->GripperSize; gripper_i++){
            for (int joint_i = 0; joint_i < (int)state->GripperJointSize[gripper_i]; joint_i++){
                sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->GripperJointPos[gripper_i][joint_i]);
            }
        }
    }else{
        sprintf(&(send_buffer[strlen(send_buffer)]), "#");
        sprintf(&(send_buffer[strlen(send_buffer)]), "#");
    }
}

void CuarmMessageHandler::unpack_panel_state(PanelState* state, char* receive_buffer){
    int index = 0;
    scan_type<PanelRemoteState, int>(receive_buffer, index, state->state);

    //Arm 
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(state->ArmSize));
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(state->JointSize[arm_i]));
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int joint_i = 0; joint_i < state->JointSize[arm_i]; joint_i++){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->JointPos[arm_i][joint_i]));
        }
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int joint_i = 0; joint_i < state->JointSize[arm_i]; joint_i++){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->JointVel[arm_i][joint_i]));
        }
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int joint_i = 0; joint_i < state->JointSize[arm_i]; joint_i++){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->JointTor[arm_i][joint_i]));
        }
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int i = 0; i < 7; i++){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->EEPose[arm_i][i]));
        }
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int i = 0; i < 7; i++){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->ToolPose[arm_i][i]));
        }
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int joint_i = 0; joint_i < state->JointSize[arm_i]; joint_i++){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->interpolated_target[arm_i][joint_i]));
        }
    }

    //Gripper
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(state->GripperSize));
    if (state->GripperSize > 0){
        for (int gripper_i = 0; gripper_i < state->GripperSize; gripper_i++){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(state->GripperJointSize[gripper_i]));
        }
        for (int gripper_i = 0; gripper_i < state->GripperSize; gripper_i++){
            for (int joint_i = 0; joint_i < state->GripperJointSize[gripper_i]; joint_i++){
                sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->GripperJointPos[gripper_i][joint_i]));
            }
        }
    }else{
        //If no gripper, skip the two fields for gripper joint size and position
        index = get_next_data_index(receive_buffer, index);
        index = get_next_data_index(receive_buffer, index);
    }
}

void CuarmMessageHandler::pack_planner_command(PlannerCommand* command, char* send_buffer, int buffer_size){
    memset(send_buffer, 0, buffer_size);
    sprintf(send_buffer, "%hhd#", (uint8_t)command->connection_state);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%d#", (int)command->command_mode);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->ArmSize);
    for (int arm_i = 0; arm_i < command->ArmSize; arm_i++){
        sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->JointSize[arm_i]);
        for (int i = 0; i < command->JointSize[arm_i]; ++ i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->Target[arm_i][i]);
        }
    }
}

void CuarmMessageHandler::unpack_planner_command(PlannerCommand* command, char* receive_buffer){
    int index = 0;
    scan_type<ConnectionState, int>(receive_buffer, index=get_next_data_index(receive_buffer, index), command->connection_state);
    scan_type<ControlType, int>(receive_buffer, index=get_next_data_index(receive_buffer, index), command->command_mode);
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->ArmSize));
    for (int arm_i = 0; arm_i < command->ArmSize; arm_i++){
        sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->JointSize[arm_i]));
        for (int i = 0; i < command->JointSize[arm_i]; ++ i) {
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%e#", &(command->Target[arm_i][i]));
        }
    }
}

void CuarmMessageHandler::unpack_planner_state(PlannerState* state, char* receive_buffer){
    // Legacy API requires a NUL-terminated string; UDP uses the length-aware API below.
    if (!unpack_planner_state_checked(state, receive_buffer, std::strlen(receive_buffer)))
        state->ArmSize = 0;
}

bool CuarmMessageHandler::unpack_planner_state_checked(PlannerState* output, const char* receive_buffer, size_t length){
    if (!output || !receive_buffer) return false;
    try {
        PlannerState temporary{};
        auto* state = &temporary;
        cuarm_wire::Reader reader(receive_buffer, length);

        reader.read(state->received_panel_command_timestamp);
        reader.read(state->send_timestamp);
        reader.read(state->setting_update_finished);
        reader.read(state->received_sequence_id);
        reader.read(state->ArmSize);
        cuarm_wire::require_count(state->ArmSize, MAX_ARM_SIZE);
        for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
            reader.read(state->JointSize[arm_i]);
            cuarm_wire::require_count(state->JointSize[arm_i], MAX_MOTOR_SIZE);
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->enabled_joint[arm_i][i]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->JointPos[arm_i][i]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->JointVel[arm_i][i]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->JointTor[arm_i][i]);
            }

        
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->MotorPos[arm_i][i]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->MotorVel[arm_i][i]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->MotorCur[arm_i][i]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->MotorTor[arm_i][i]);
            }

            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                for (int j = 0; j < 7; j++) {
                    reader.read(state->JointPose[arm_i][i][j]);
                }
            }
            for (int j = 0; j < 7; j++) {
                reader.read(state->EEPose[arm_i][j]);
            }
            for (int j = 0; j < 7; j++) {
                reader.read(state->ToolPose[arm_i][j]);
            }

            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->interpolated_target[arm_i][i]);
            }
        }

        //Gripper related
        reader.read(state->GripperSize);
        cuarm_wire::require_count(state->GripperSize, MAX_ARM_SIZE);
        for (int gri_i = 0; gri_i < state->GripperSize; gri_i++){
            reader.read(state->GripperJointSize[gri_i]);
            cuarm_wire::require_count(state->GripperJointSize[gri_i], MAX_JOINT_SIZE);
            for (int i = 0; i < state->GripperJointSize[gri_i]; ++ i){
                reader.read(state->GripperJointPos[gri_i][i]);
            }
            reader.read(state->GripperSpeed[gri_i]);
            reader.read(state->GripperForce[gri_i]);
            reader.read(state->GripperCommandId[gri_i]);
            reader.read(state->GripperStatus[gri_i]);
        }

        //Config setting
        for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
            reader.read(state->tool_offset[arm_i][0]);
            reader.read(state->tool_offset[arm_i][1]);
            reader.read(state->tool_offset[arm_i][2]);
        }
        for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_soft_limit_position[arm_i][i][0]);
                reader.read(state->arm_soft_limit_position[arm_i][i][1]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_soft_limit_velocity[arm_i][i][0]);
                reader.read(state->arm_soft_limit_velocity[arm_i][i][1]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_soft_limit_torque[arm_i][i][0]);
                reader.read(state->arm_soft_limit_torque[arm_i][i][1]);
            }

            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_hard_limit_position[arm_i][i][0]);
                reader.read(state->arm_hard_limit_position[arm_i][i][1]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_hard_limit_velocity[arm_i][i][0]);
                reader.read(state->arm_hard_limit_velocity[arm_i][i][1]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_hard_limit_torque[arm_i][i][0]);
                reader.read(state->arm_hard_limit_torque[arm_i][i][1]);
            }

            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_follow_limit_position[arm_i][i]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_follow_limit_velocity[arm_i][i]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_follow_limit_torque[arm_i][i]);
            }

            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_jump_limit_position[arm_i][i]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_jump_limit_velocity[arm_i][i]);
            }
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_jump_limit_torque[arm_i][i]);
            }
        }

        for (int gri_i = 0; gri_i < state->GripperSize; gri_i++){
            for (int i = 0; i < state->GripperJointSize[gri_i]; ++ i){
                reader.read(state->gripper_soft_limit_position[gri_i][i][0]);
                reader.read(state->gripper_soft_limit_position[gri_i][i][1]);
            }
            for (int i = 0; i < state->GripperJointSize[gri_i]; ++ i){
                reader.read(state->gripper_hard_limit_position[gri_i][i][0]);
                reader.read(state->gripper_hard_limit_position[gri_i][i][1]);
            }
        }

        reader.read(state->system_state);
        reader.read(state->plan_result);
        reader.read(state->system_diagnostic_flags);
        for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
            for (int i = 0; i < state->JointSize[arm_i]; ++ i){
                reader.read(state->arm_joint_diagnostic_flags[arm_i][i]);
            }
        }
        bool has_waypoint_status = false;
        while (!reader.empty()) {
            const auto extension = reader.next();
            if (extension == "CUWP1") {
                // Workspace controllers append a completion bit for each arm.
                uint32_t mask = 0;
                reader.read(mask);
                if (has_waypoint_status || (mask >> state->ArmSize) != 0)
                    throw cuarm_wire::InvalidPacket("UDP invalid waypoint status");
                has_waypoint_status = true;
                continue;
            }
            if (extension != "MOVEL_TCP") throw cuarm_wire::InvalidPacket("UDP unknown state extension");
            unsigned arm = 0;
            reader.read(arm);
            if (arm >= state->ArmSize || state->move_l_base_valid[arm])
                throw cuarm_wire::InvalidPacket("UDP invalid or duplicate MOVEL arm");
            for (auto& value : state->move_l_base_pose[arm]) reader.read(value);
            state->move_l_base_sequence[arm] = state->received_sequence_id;
            state->move_l_base_valid[arm] = true;
        }
        reader.finish();
        *output = temporary;
        return true;
    } catch (const cuarm_wire::InvalidPacket&) {
        return false;
    }
}

void CuarmMessageHandler::pack_planner_state(PlannerState* state, char* send_buffer, int buffer_size){
    cuarm_wire::validate_dimensions(*state);
    cuarm_wire::Writer writer(send_buffer, buffer_size);
    writer.append("%ld#", state->received_panel_command_timestamp);
    writer.append("%ld#", state->send_timestamp);
    writer.append("%d#", (int)state->setting_update_finished);
    writer.append("%u#", state->received_sequence_id);
    writer.append("%hhd#", state->ArmSize);
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        writer.append("%hhd#", state->JointSize[arm_i]);
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%d#", (int)state->enabled_joint[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->JointPos[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->JointVel[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->JointTor[arm_i][i]);
        }

        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->MotorPos[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->MotorVel[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->MotorCur[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->MotorTor[arm_i][i]);
        }

        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            for (int j = 0; j < 7; ++ j){
                writer.append("%f#", state->JointPose[arm_i][i][j]);
            }
        }
        for (int j = 0; j < 7; ++ j){
            writer.append("%f#", state->EEPose[arm_i][j]);
        }
        for (int j = 0; j < 7; ++ j){
            writer.append("%f#", state->ToolPose[arm_i][j]);
        }
        
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->interpolated_target[arm_i][i]);
        }
    }

    //Gripper related
    writer.append("%hhd#", state->GripperSize);
    for (int gri_i = 0; gri_i < state->GripperSize; gri_i++){
        writer.append("%hhd#", state->GripperJointSize[gri_i]);
        for (int i = 0; i < state->GripperJointSize[gri_i]; ++ i){
            writer.append("%f#", state->GripperJointPos[gri_i][i]);
        }
        writer.append("%hu#", state->GripperSpeed[gri_i]);
        writer.append("%hu#", state->GripperForce[gri_i]);
        writer.append("%u#", state->GripperCommandId[gri_i]);
        writer.append("%hhu#", state->GripperStatus[gri_i]);
    }

    //Config setting
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        writer.append("%f#", state->tool_offset[arm_i][0]);
        writer.append("%f#", state->tool_offset[arm_i][1]);
        writer.append("%f#", state->tool_offset[arm_i][2]);
    }
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_soft_limit_position[arm_i][i][0]);
            writer.append("%f#", state->arm_soft_limit_position[arm_i][i][1]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_soft_limit_velocity[arm_i][i][0]);
            writer.append("%f#", state->arm_soft_limit_velocity[arm_i][i][1]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_soft_limit_torque[arm_i][i][0]);
            writer.append("%f#", state->arm_soft_limit_torque[arm_i][i][1]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_hard_limit_position[arm_i][i][0]);
            writer.append("%f#", state->arm_hard_limit_position[arm_i][i][1]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_hard_limit_velocity[arm_i][i][0]);
            writer.append("%f#", state->arm_hard_limit_velocity[arm_i][i][1]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_hard_limit_torque[arm_i][i][0]);
            writer.append("%f#", state->arm_hard_limit_torque[arm_i][i][1]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_follow_limit_position[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_follow_limit_velocity[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_follow_limit_torque[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_jump_limit_position[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_jump_limit_velocity[arm_i][i]);
        }
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%f#", state->arm_jump_limit_torque[arm_i][i]);
        }
    }
    for (int gri_i = 0; gri_i < state->GripperSize; gri_i++){
        for (int i = 0; i < state->GripperJointSize[gri_i]; ++ i){
            writer.append("%f#", state->gripper_soft_limit_position[gri_i][i][0]);
            writer.append("%f#", state->gripper_soft_limit_position[gri_i][i][1]);
        }
        for (int i = 0; i < state->GripperJointSize[gri_i]; ++ i){
            writer.append("%f#", state->gripper_hard_limit_position[gri_i][i][0]);
            writer.append("%f#", state->gripper_hard_limit_position[gri_i][i][1]);
        }
    }

    writer.append("%d#", (int)state->system_state);
    writer.append("%d#", (int)state->plan_result);
    writer.append("%u#", state->system_diagnostic_flags);
    for (int arm_i = 0; arm_i < state->ArmSize; arm_i++){
        for (int i = 0; i < state->JointSize[arm_i]; ++ i){
            writer.append("%u#", state->arm_joint_diagnostic_flags[arm_i][i]);
        }
    }
    if (state->setting_update_finished) return;
    // Only origins belonging to this ACK are included.
    for (unsigned arm = 0; arm < state->ArmSize; ++arm) {
        if (!state->move_l_base_valid[arm] ||
            state->move_l_base_sequence[arm] != state->received_sequence_id) continue;
        const auto& pose = state->move_l_base_pose[arm];
        writer.append("MOVEL_TCP#%u#%.9g#%.9g#%.9g#%.9g#%.9g#%.9g#%.9g#", arm,
            pose[0], pose[1], pose[2], pose[3], pose[4], pose[5], pose[6]);
    }
}

void CuarmMessageHandler::pack_remote_panel_command(RemotePanelCommand* command, char* send_buffer, int buffer_size){
    memset(send_buffer, 0, buffer_size);
    sprintf(send_buffer, "%f#", command->interpolation_acceleration_time);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->no_interpolation_max_velocity_ratio);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%d#", (int)command->target_type);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%d#", (int)command->actuator_mode);
    
    //Arm
    sprintf(&(send_buffer[strlen(send_buffer)]), "%d#", (int)command->arm_target_mode);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->ArmSize);
    for (int arm_i = 0; arm_i < (int)command->ArmSize; arm_i++){
        sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->ArmJointSize[arm_i]);
    }
    for (int arm_i = 0; arm_i < command->ArmSize; arm_i++){
        for (int joint_i = 0; joint_i < (int)command->ArmJointSize[arm_i]; joint_i++){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->ArmJointCmd[arm_i][joint_i]);
        }
    }

    //Path
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->ArmWaypointSize);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->ArmWaypointDt);
    for (int point_i =0; point_i < command->ArmWaypointSize; point_i++){
        for (int arm_i = 0; arm_i < command->ArmSize; arm_i++){
            for (int joint_i =0; joint_i < (int)command->ArmJointSize[arm_i]; joint_i++){
                sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->ArmWaypointCmd[point_i][arm_i][joint_i]);
            }
        }
    }

    //Gripper
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->GripperSize);
    for (int gripper_i = 0; gripper_i < (int)command->GripperSize; gripper_i++){
        sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->GripperJointSize[gripper_i]);
    }
    for (int gripper_i = 0; gripper_i < command->GripperSize; gripper_i++){
        for (int joint_i = 0; joint_i < (int)command->GripperJointSize[gripper_i]; joint_i++){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->GripperJointCmd[gripper_i][joint_i]);
        }
    }
}

void CuarmMessageHandler::unpack_remote_panel_command(RemotePanelCommand* command, char* receive_buffer){
    int index = 0;
    sscanf(receive_buffer, "%f#", &(command->interpolation_acceleration_time));
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(command->no_interpolation_max_velocity_ratio));
    scan_type<ControlType, int>(receive_buffer, index=get_next_data_index(receive_buffer, index), command->target_type);
    scan_type<ControlType, int>(receive_buffer, index=get_next_data_index(receive_buffer, index), command->actuator_mode);

    //Arm 
    scan_type<PanelTargetMode, int>(receive_buffer, index=get_next_data_index(receive_buffer, index), command->arm_target_mode);
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->ArmSize));
    for (int arm_i = 0; arm_i < command->ArmSize; arm_i++){
        sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->ArmJointSize[arm_i]));
    }
    for (int arm_i = 0; arm_i < command->ArmSize; arm_i++){
        for (int joint_i = 0; joint_i < command->ArmJointSize[arm_i]; joint_i++){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(command->ArmJointCmd[arm_i][joint_i]));
        }
    }

    //Path
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->ArmWaypointSize));
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(command->ArmWaypointDt));
    if (command->ArmWaypointSize > 0){
        for (int point_i =0; point_i < command->ArmWaypointSize; point_i++){
            for (int arm_i = 0; arm_i < command->ArmSize; arm_i++){
                for (int joint_i =0; joint_i < command->ArmJointSize[arm_i]; joint_i++){
                    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(command->ArmWaypointCmd[point_i][arm_i][joint_i]));
                }
            }
        }
    }else{
        index = get_next_data_index(receive_buffer, index); //Remove a redundant #
    }
    
    //Gripper
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->GripperSize));
    for (int gripper_i = 0; gripper_i < command->GripperSize; gripper_i++){
        sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->GripperJointSize[gripper_i]));
    }
    for (int gripper_i = 0; gripper_i < command->GripperSize; gripper_i++){
        for (int joint_i = 0; joint_i < command->GripperJointSize[gripper_i]; joint_i++){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(command->GripperJointCmd[gripper_i][joint_i]));
        }
    }
}

void CuarmMessageHandler::pack_panel_config_command(PanelConfigCommand* command, char* send_buffer, int buffer_size){
    memset(send_buffer, 0, buffer_size);

    sprintf(&(send_buffer[strlen(send_buffer)]), "%d#", (int)command->read_only);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hu#", command->remote_udp_port);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->arm_size);
    for (int arm_i = 0; arm_i < command->arm_size; arm_i++){
        sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->arm_joint_size[arm_i]);
    }

    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int arm_i = 0; arm_i < command->arm_size; ++ arm_i){
            for (int joint_i = 0; joint_i < command->arm_joint_size[arm_i]; ++ joint_i){
                sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->joint_soft_limit_position[limit_i][arm_i][joint_i]);
            }
        }
    }

    for (int arm_i = 0; arm_i < command->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < command->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->joint_soft_limit_velocity[arm_i][joint_i]);
        }
    }

    for (int arm_i = 0; arm_i < command->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < command->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->joint_soft_limit_torque[arm_i][joint_i]);
        }
    }

    //Gripper
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->gripper_size);
    for (int gripper_i = 0; gripper_i < command->gripper_size; ++ gripper_i){
        sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", command->gripper_joint_size[gripper_i]);
    }
    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int gripper_i = 0; gripper_i < command->gripper_size; ++ gripper_i){
            for (int joint_i = 0; joint_i < command->gripper_joint_size[gripper_i]; ++ joint_i){
                sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->gripper_soft_limit_position[limit_i][gripper_i][joint_i]);
            }
        }
    }
    
    for (int gripper_i = 0; gripper_i < command->gripper_size; gripper_i++){
        for (int i = 0; i < 3; ++ i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", command->tool_offset[gripper_i][i]);
        }
    }

}

void CuarmMessageHandler::unpack_panel_config_command(PanelConfigCommand* command, char* receive_buffer){
    int index = 0;

    scan_type<bool, int>(receive_buffer, index, command->read_only);
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hu#", &(command->remote_udp_port));
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->arm_size));
    for (int arm_i = 0; arm_i < command->arm_size; arm_i++){
        sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->arm_joint_size[arm_i]));
    }

    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int arm_i = 0; arm_i < command->arm_size; ++ arm_i){
            for (int joint_i = 0; joint_i < command->arm_joint_size[arm_i]; ++ joint_i){
                sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(command->joint_soft_limit_position[limit_i][arm_i][joint_i]));
            }
        }
    }

    for (int arm_i = 0; arm_i < command->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < command->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(command->joint_soft_limit_velocity[arm_i][joint_i]));
        }
    }

    for (int arm_i = 0; arm_i < command->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < command->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(command->joint_soft_limit_torque[arm_i][joint_i]));
        }
    }

    //Gripper
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->gripper_size));
    for (int gripper_i = 0; gripper_i < command->gripper_size; ++ gripper_i){
        sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(command->gripper_joint_size[gripper_i]));
    }
    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int gripper_i = 0; gripper_i < command->gripper_size; ++ gripper_i){
            for (int joint_i = 0; joint_i < command->gripper_joint_size[gripper_i]; ++ joint_i){
                sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(command->gripper_soft_limit_position[limit_i][gripper_i][joint_i]));
            }
        }
    }
    
    for (int gripper_i = 0; gripper_i < command->gripper_size; ++ gripper_i){
        for (int i = 0; i < 3; ++ i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(command->tool_offset[gripper_i][i]));
        }
    }
}

void CuarmMessageHandler::pack_rt_config_state(RtConfigState* state, char* send_buffer, int buffer_size){
    memset(send_buffer, 0, buffer_size);

    sprintf(&(send_buffer[strlen(send_buffer)]), "%s#", state->server_udp_ip);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%s#", state->client_udp_ip);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hu#", state->server_udp_port);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hu#", state->client_udp_port);
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", state->arm_size);
    for (int arm_i = 0; arm_i < state->arm_size; arm_i++){
        sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", state->arm_joint_size[arm_i]);
    }

    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
            for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
                sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_soft_limit_position[limit_i][arm_i][joint_i]);
            }
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_soft_limit_velocity[arm_i][joint_i]);
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_soft_limit_torque[arm_i][joint_i]);
        }
    }

    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
            for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
                sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_hard_limit_position[limit_i][arm_i][joint_i]);
            }
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_hard_limit_velocity[arm_i][joint_i]);
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_hard_limit_torque[arm_i][joint_i]);
        }
    }

    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_follow_limit_position[arm_i][joint_i]);
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_follow_limit_velocity[arm_i][joint_i]);
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_follow_limit_torque[arm_i][joint_i]);
        }
    }

    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_jump_limit_position[arm_i][joint_i]);
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->joint_jump_limit_torque[arm_i][joint_i]);
        }
    }

    //Gripper
    sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", state->gripper_size);
    for (int gripper_i = 0; gripper_i < state->gripper_size; ++ gripper_i){
        sprintf(&(send_buffer[strlen(send_buffer)]), "%hhd#", state->gripper_joint_size[gripper_i]);
    }
    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int gripper_i = 0; gripper_i < state->gripper_size; ++ gripper_i){
            for (int joint_i = 0; joint_i < state->gripper_joint_size[gripper_i]; ++ joint_i){
                sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->gripper_joint_soft_limit_position[limit_i][gripper_i][joint_i]);
            }
        }
    }
    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int gripper_i = 0; gripper_i < state->gripper_size; ++ gripper_i){
            for (int joint_i = 0; joint_i < state->gripper_joint_size[gripper_i]; ++ joint_i){
                sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->gripper_joint_hard_limit_position[limit_i][gripper_i][joint_i]);
            }
        }
    }

    for (int gripper_i = 0; gripper_i < state->gripper_size; gripper_i++){
        for (int i = 0; i < 3; ++ i){
            sprintf(&(send_buffer[strlen(send_buffer)]), "%f#", state->tool_offset[gripper_i][i]);
        }
    }
}

void CuarmMessageHandler::unpack_rt_config_state(RtConfigState* state, char* receive_buffer){
    int index = 0;
    char ip_format[10];
    snprintf(ip_format, sizeof(ip_format), "%%%d[^#]", 14);

    sscanf(receive_buffer, ip_format, state->server_udp_ip);
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), ip_format, state->client_udp_ip);
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hu#", &(state->server_udp_port));
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hu#", &(state->client_udp_port));
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(state->arm_size));
    for (int arm_i = 0; arm_i < state->arm_size; arm_i++){
        sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(state->arm_joint_size[arm_i]));
    }

    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
            for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
                sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_soft_limit_position[limit_i][arm_i][joint_i]));
            }
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_soft_limit_velocity[arm_i][joint_i]));
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_soft_limit_torque[arm_i][joint_i]));
        }
    }

    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
            for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
                sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_hard_limit_position[limit_i][arm_i][joint_i]));
            }
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_hard_limit_velocity[arm_i][joint_i]));
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_hard_limit_torque[arm_i][joint_i]));
        }
    }

    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_follow_limit_position[arm_i][joint_i]));
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_follow_limit_velocity[arm_i][joint_i]));
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_follow_limit_torque[arm_i][joint_i]));
        }
    }

    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_jump_limit_position[arm_i][joint_i]));
        }
    }
    for (int arm_i = 0; arm_i < state->arm_size; ++ arm_i){
        for (int joint_i = 0; joint_i < state->arm_joint_size[arm_i]; ++ joint_i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->joint_jump_limit_torque[arm_i][joint_i]));
        }
    }

    //Gripper
    sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(state->gripper_size));
    for (int gripper_i = 0; gripper_i < state->gripper_size; ++ gripper_i){
        sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%hhd#", &(state->gripper_joint_size[gripper_i]));
    }
    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int gripper_i = 0; gripper_i < state->gripper_size; ++ gripper_i){
            for (int joint_i = 0; joint_i < state->gripper_joint_size[gripper_i]; ++ joint_i){
                sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->gripper_joint_soft_limit_position[limit_i][gripper_i][joint_i]));
            }
        }
    }
    for (int limit_i = 0; limit_i < 2; ++ limit_i){
        for (int gripper_i = 0; gripper_i < state->gripper_size; ++ gripper_i){
            for (int joint_i = 0; joint_i < state->gripper_joint_size[gripper_i]; ++ joint_i){
                sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->gripper_joint_hard_limit_position[limit_i][gripper_i][joint_i]));
            }
        }
    }
    
    for (int gripper_i = 0; gripper_i < state->gripper_size; gripper_i++){
        for (int i = 0; i < 3; ++ i){
            sscanf(&(receive_buffer[index = get_next_data_index(receive_buffer, index)]), "%f#", &(state->tool_offset[gripper_i][i]));
        }
    }
}
