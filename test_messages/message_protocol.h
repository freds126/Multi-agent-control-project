#ifndef MESSAGE_PROTOCOL_H
#define MESSAGE_PROTOCOL_H

#define WAKEUP_M 0
#define ACK_M 1
#define GAIN_START 2
#define GAIN_ACK 3
#define GAIN_STOP 4
#define U_CALC 5
#define REF_CHANGE 6
#define CMD 7
#define U_OPT_DA 8
#define LAMBDA_OPT_DA 9
#define LOWER_BOUND_CHANGE 10
#define CMD_R 0x19
#define CMD_SET_PWM         0x20  // For 'u'
//#define REF_CHANGE          0x21  // For 'r'
#define CMD_SET_FB_CTRL     0x22  // For 'f'
#define CMD_SET_OCCUPANCY   0x23  // For 'o'
#define CMD_SET_ANTI_WINDUP 0x24  // For 'a'
#define CMD_PRINT_ON        0x25  // For 's'
#define CMD_PRINT_OFF       0x26  // For 'S'
#define CMD_GET_VALUE       0x27  // For 'g'
#define ACK_CMD_GET_VALUE   0x28  //get back the message
#define CMD_SET_OCCUPIED_LB    0x29  // Set lower bound illuminance for occupied state
#define CMD_SET_UNOCCUPIED_LB  0x30  // Set lower bound illuminance for unoccupied state
#define CMD_SET_ENERGY_COST    0x31
#endif