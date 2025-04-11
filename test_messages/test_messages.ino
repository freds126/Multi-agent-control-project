#include "mcp2515.h"
#include "pid.h"
#include "message_protocol.h"
#include <CircularBuffer.hpp>
#define NUMBER_OF_NODES 3

pico_unique_board_id_t pico_board_id; // full id
uint8_t node_address; // short id
struct can_frame canMsgTx;
struct can_frame canMsgRx;
int NUM_ACTIVE_NODES = 1;
unsigned long counter{0};
MCP2515::ERROR err;
unsigned long prev_time = 0;
unsigned long curr_time = 0;
uint8_t unsigned long time_to_write;
unsigned long write_delay {1000};
const int BUFSZ = 100;
char printbuf[BUFSZ];
MCP2515 can0 {spi0, 17, 19, 16, 18, 10000000};
uint8_t errorFlags;
const int DAC_RANGE=4096;
const int writeFreq = 30000;
const int LED_PIN=15;
const int MAX_DISTURBANCE = 20;
int DUAL_ITERATIONS = 0;
int u = 0;
int u_ff = 0;
int u_pid = 0;
int U_ITERATIONS=0;
int U_RECEIVED = 0;
int U_OPT_RECEIVED = 0;
int U_LAMBDA_RECEIVED = 0;
int U_ITERATIONS_OPT = 0;
int MAX_ITER=10;
bool disturbance_change = 1;
int u_ff_final{0};
float d{0};
float old_disturbance{0};
const int NUM_SAMPLES = 100;
float readBuffer[NUM_SAMPLES]= {0};
int sampleIndex = 0;
int u_count_recv=0, u_count_sent=0;
struct nodes_struct {
  int node_address;
  bool active;
  float  gain;
  //gready
  int u;
  //dual
  int u_opt{0};
  float lambda{0};
  float lambda_k{0};
};
nodes_struct nodes[3];
int u_opt;
float alpha = 200, q=0.015; // step size for primal update
//int cost{1};
float my_lambda{0};
int lowerBoundOccupied =  30;  
int lowerBoundUnoccupied = 5;
int currentIlluminanceLowerBound = 5;
int energyCost=5;
/*****************************my old variables********************************************/
//data variables
CircularBuffer<float,6000> lux_saved;  
CircularBuffer<float,6000> u_saved;   
CircularBuffer<float,6000> r_saved;   
CircularBuffer<float,6000> t_saved;   
CircularBuffer<float,100> lux_sample;
CircularBuffer<float,100> u_sample;  
//variables to get LUX
float P_max=3.3*0.004, avg_lux, avg_u,lux;
//float G[2];
float r_test_vec[5]={12,2,5,0,12};
//float r_test_vec[5]={40,40,40,4,10};
int R = 10000, r_index=0, print_data=0;
float vcc=3.3, gama=0.9;
int read_adc, Rl,i=0, occupancy_bool=1, control_bool=1,print_lux_bool=0,print_u_bool=0;
double real_voltage,lux_sum=0, duty_cycle=0, G0_true;
float Energy{0}, v_error{0},flicker{0};
//Create a pid controller
pid my_pid {0.01, 15, 1.1 , 0.25 ,0,0.2};
int r {0};
/*************************************************************************************** */
int calculate_ref_dual(float d){
  float lux=d;
  for(i=0;i<NUMBER_OF_NODES;i++){
    lux += (nodes[i].u_opt * nodes[i].gain);
  }
  return(lux);
}

/*dual ascen algorithm*/
int compute_u_dual(float d) {
  // Gradient-based primal update
  float u_opt_new = -energyCost;
  for(i=0;i<NUMBER_OF_NODES;i++){
    if(nodes[i].node_address==node_address){
      u_opt_new += (my_lambda * nodes[i].gain);
    }
    else{
      u_opt_new += (nodes[i].lambda_k);
    }
  }
  u_opt_new=u_opt_new/(2*q);
  //make the average for better convergence
  u_opt_new = 0.5 * u_opt_new + 0.5 * u_opt;
  //check saturation
  if(u_opt_new>4095)
    u_opt_new=4095;
  else if(u_opt_new<0)
    u_opt_new=0;
  //previous u is now the new u
  u_opt=u_opt_new;
  //update my u_opt in the struct vector [nodes]
  for(i=0;i<NUMBER_OF_NODES;i++){
    if(nodes[i].node_address==node_address){
      nodes[i].u_opt=u_opt_new;
    }
  }
  return u_opt_new;
}

float compute_l_dual(float d) {
  // Gradient-based dual update
  float sum=0, lambda ;
  for(i=0;i<NUMBER_OF_NODES;i++){
      sum += -(nodes[i].u_opt * nodes[i].gain);
  }
  
  lambda= my_lambda+ alpha*(sum-d+currentIlluminanceLowerBound);
  if(lambda <0){
    lambda=0;
  }
  return lambda;
}
/*calculates the PWM needed to reach the reference based on the other luminaires
(greedy algorithm)*/
int calculate_u(int r, float d){
  int i,u=0;
  float my_gain=0;
  //u1(i) = (r1 - d1)/k11 - k12*u2(i-1)/k11 - k13*u3(i-1)/k11;
  for(i=0;i<NUMBER_OF_NODES;i++){
    if(nodes[i].node_address==node_address){
      my_gain=nodes[i].gain;
      u+= (r - d);
    }
    else{
      //u += nodes[i].gain * nodes[i].u;
      u -= nodes[i].gain * nodes[i].u;
    }
  }
  u=u/my_gain;
  if(u<0){
    u=0;
  }
  else if(u>4095){
    u=4095;
  }
  return(u);
}

float Get_Gain(float Lux0, float LuxMax){
  float Gain=(LuxMax-Lux0)/4095.0;
  return Gain;
}

void setup() {
  pico_get_unique_board_id(&pico_board_id);
  node_address = pico_board_id.id[7]; //check
  canMsgTx.can_id = node_address;
  analogReadResolution(12);
  analogWriteFreq(writeFreq); //300KHz
  analogWriteRange(DAC_RANGE); //Max PWM
  Serial.begin();
  can0.reset();
  can0.setBitrate(CAN_1000KBPS);
  can0.setNormalMode(); //setLoopbackMode()debug
  unsigned long current_time = millis();
  time_to_write = current_time + write_delay;
  
 
  for (int i = 1;i < NUMBER_OF_NODES;i++) {
    nodes[i].active = 0;
    nodes[i].node_address = -1;
    
  }
  nodes[0].node_address = node_address;
  nodes[0].active = 1;

  wake_up();  
  Serial.println("Wake up finished...");
  Serial.println("nodes: ");
  for (int i = 0;i <NUMBER_OF_NODES ;i++) {
    Serial.print("node: ");Serial.print(nodes[i].node_address);Serial.print(" active: ");Serial.println(nodes[i].active);
  }
  uint8_t data[1] ,recv_buffer[8], send_buffer[8]; 
  //calculate lux at 0
  int pwm_value=0,acks=0,light_on=0,light_off=0,sender_id;
  float read_adc = analogRead(A0);
  float Lux0=analogToLux(read_adc),LuxMax;
  delay(3000);

  for (int i = 0;i < NUMBER_OF_NODES;i++) {
    if(node_address==nodes[i].node_address){
      pwm_value=4095;
      analogWrite(LED_PIN, pwm_value);
      //send message saying the light is turned on
      send_message_k(GAIN_START, send_buffer,0); // send wake up msg

      delay(1000);
      read_adc = analogRead(A0);
      LuxMax=analogToLux(read_adc);
      nodes[i].gain = Get_Gain(Lux0, LuxMax);
      // here recive two acks and
      while(acks<NUMBER_OF_NODES-1){
        if((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK){
          sender_id=can_frame_to_msg( &canMsgRx, recv_buffer );
          if ((recv_buffer[0] == GAIN_ACK))
            acks++;
        }
      }
      
      acks=0;
      pwm_value=0;
      analogWrite(LED_PIN, pwm_value);
      //send message saying the light is turned off
      send_message_k(GAIN_STOP,send_buffer,0); // send wake up msg

    }
    else{
      //wait for message saying the light is turned on
      while(light_on<1){
        if((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK){
          sender_id=can_frame_to_msg( &canMsgRx, recv_buffer );
          if ((recv_buffer[0] == GAIN_START)&&(sender_id==nodes[i].node_address))
            light_on++;
        }
      }
      light_on=0;
      delay(1000);
      read_adc = analogRead(A0);
      LuxMax=analogToLux(read_adc);
      nodes[i].gain = Get_Gain(Lux0, LuxMax);
      //send ack
      send_message_k(GAIN_ACK,send_buffer,0); // send wake up msg
      //wait for message saying the light is turned off
      while(light_off<1){
        if((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK){
          sender_id=can_frame_to_msg( &canMsgRx, recv_buffer );
          if ((recv_buffer[0] == GAIN_STOP)&&(sender_id==nodes[i].node_address))
            light_off++;
        }
      }
      light_off=0;
      delay(500);//dont know if its necessary because if this node is next he could send a message right after
    }
  }
  //Serial.print("My node is: ")Serial.println(node_address);
  for (int i = 0;i < NUMBER_OF_NODES;i++) {
    Serial.print("gain to node: ");Serial.print(nodes[i].node_address);Serial.print(" ");Serial.println(nodes[i].gain,7);
  }
}


/**************************************READ MESSAGES****************************************** */

//Unpacks the CAN frame contents from a received message into a byte vector
int can_frame_to_msg(can_frame * frm, uint8_t * b ) {
  int id;
  int n_bytes = frm -> can_dlc;
  id=frm->can_id;
  for(int i=0;i<n_bytes;i++){
    b[i] = frm->data[i];
  }
  return(id);
}

/*reads part of the byte vector "b" from a received message starting at "start_index"
and converts it to an integer, you have to specify how many bytes you want to convert at a time
Returns the message as an integer
Note: you have to call this function for each different value in the data of the message*/
int bytes_to_msg_k(uint8_t * b, int n_bytes, int start_index) {
  int k = 0;
  int message_value_int = 0;
  for(int i = start_index; i < start_index + n_bytes; i++){
    message_value_int += (b[i] << 8*(k));
    k++;
  }
  return(message_value_int);
}
void msg_to_bytes_string(char* msg, uint8_t * bytes,int n_bytes,int start_index){
  int k=0;
  for(int i= start_index;i<start_index+n_bytes;i++){ // n_bytes is size of msg, excluding msg type
    bytes[i] = (int) msg[i];
    k++;
  }
}

/*packs an integer "msg" to "n_bytes" bytes, starting at "start_index" of "bytes" vector
note: it's the reverse operation of bytes_to_msg_k*/
void msg_to_bytes_k(uint32_t msg, uint8_t * bytes,int n_bytes, int start_index) {
  int k=0;
  for(int i= start_index;i<start_index+n_bytes;i++){ // n_bytes is size of msg, excluding msg type
    bytes[i] = (msg >> 8*(k));
    k++;
  }
} 
/*sends a byte vector "m_bytes" of size "m_size" as a message of type "messag_type" */
void send_message_k(unsigned int message_type, uint8_t* m_bytes, int m_size){
  canMsgTx.can_dlc = m_size + 1; // m_size is size of msg, excluding msg_type
  canMsgTx.can_id = node_address;
  //send message
  canMsgTx.data[0] = message_type;

  for(int i=0;i<m_size;i++){
    canMsgTx.data[i+1]=m_bytes[i];
  }
  /*
  if (message_type == REF_CHANGE) {
    Serial.print("sent id: ");Serial.print(node_address);Serial.print(" | sent type ");Serial.print(canMsgTx.data[0]);
    if(m_size>0) {
      Serial.print(" | sent ack id: ");Serial.println(canMsgTx.data[1]);
    }  // debugging
  }*/
  err = can0.sendMessage(&canMsgTx);
  if (err != MCP2515::ERROR_OK) {
      //Serial.println("Failed to send message.");
  }
}

float analogToLux(int read_adc) {
  float b=6.1,m=-0.8,vcc = 3.3,R=10000;
  float real_voltage=read_adc*vcc/DAC_RANGE;
  float Rl=(vcc/real_voltage-1)*R;
  float Lux = pow(10,(log10(Rl)-b)/m);
  return Lux; 
}

void wake_up() {
  unsigned long send_delay = 1000;
  uint8_t recv_buffer[8], send_buffer[8];
  int sender_id;
  unsigned long curr_time = millis();
  prev_time = curr_time;  // ensure prev_time is initialized

  while (NUM_ACTIVE_NODES < NUMBER_OF_NODES) {
    curr_time = millis();

    // Send wakeup message periodically
    if (curr_time - prev_time > 10) {
      prev_time = curr_time;
      send_message_k(WAKEUP_M, send_buffer, 0); // broadcast wake-up
      //delay(100);
    }

    // Listen for incoming messages
    while ((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK) {
      sender_id = can_frame_to_msg(&canMsgRx, recv_buffer);

      // If received message is a wake-up message
      if (recv_buffer[0] == WAKEUP_M) {
        // Check if sender is already in the list
        bool already_known = false;
        for (int i = 0; i < NUMBER_OF_NODES; i++) {
          if (nodes[i].node_address == sender_id) {
            already_known = true;
            break;
          }
        }

        // If sender is new, add to nodes list
        if (!already_known) {
          for (int i = 0; i < NUMBER_OF_NODES; i++) {
            if (nodes[i].node_address == -1) {  // free spot
              nodes[i].node_address = sender_id;
              nodes[i].active = 1;
              NUM_ACTIVE_NODES++;
              Serial.print("New active node: ");
              Serial.println(sender_id);
              break;
            }
          }
        }
      }
    }
  }

  // Final wake-up message to ensure everyone hears it
  delay(100);
  send_message_k(WAKEUP_M, send_buffer, 0);

  // Sort the nodes array by node_address using bubble sort
  for (int i = 0; i < NUMBER_OF_NODES - 1; i++) {
    for (int j = 0; j < NUMBER_OF_NODES - i - 1; j++) {
      if (nodes[j].node_address > nodes[j + 1].node_address) {
        nodes_struct temp = nodes[j];
        nodes[j] = nodes[j + 1];
        nodes[j + 1] = temp;
      }
    }
  }
}
//output saved data from circular buffer
int get_data() {
  float lux_check, r_check, u_check,t_check;
  float v_sum=0, e_sum=0, f_k_sum=0;
  double N=lux_saved.size();
  //retrieve data
  for(i=0;i<N;i++){
    //get from circular buffer
    lux_check=lux_saved[i];
    u_check=u_saved[i];
    r_check=r_saved[i];
    t_check=t_saved[i];
    //print to csv file
    Serial.print(t_check);Serial.print(",");
    Serial.print(lux_check);Serial.print(",");
    Serial.print(u_check);Serial.print(",");
    Serial.print(r_check);Serial.print(";");
    //energy
    e_sum=e_sum+u_check*0.01;
    //visbilyty error
    if(r_check-lux_check>0){
      v_sum=v_sum + r_check-lux_check;
    }
    //flicker
    if(i>1){
      float f_k_1= u_saved[i]-u_saved[i-1];
      float f_k_2=u_saved[i-1]-u_saved[i-2];
      if((u_saved[i]-u_saved[i-1])*(u_saved[i-1]-u_saved[i-2])<0){
        f_k_sum=f_k_sum+ abs(f_k_1)+ abs(f_k_2);
      }
    }
  }
  float Energy=P_max*e_sum;
  float v_error=v_sum/N;
  float flicker=f_k_sum/N;
  //Serial.println("Energy;Flicker;Visibility");
  //Serial.print(e_sum);Serial.print(";");
  //Serial.print( flicker,8 );Serial.print(";");
  //Serial.println(v_error);

  return 0;
}
//Executes commands specified by the user
//write the n
void check_command(char* buff) {
  bool print_bool = 0;
  const char *del = " ";
  uint8_t send_buffer[7], recv_buffer[7];
  
  // First token: target node id
  char *t = strtok(buff, del);
  if (t[0]=='R'){
    analogWrite(LED_PIN, 0);
    u = 0;
    r = 0;
    send_message_k(CMD_R, send_buffer, 0);
    NUM_ACTIVE_NODES=1;
    for (int i = 1;i < NUMBER_OF_NODES;i++) {
      nodes[i].active = 0;
      nodes[i].node_address = -1;
      
    }
    nodes[0].node_address = node_address;
    nodes[0].active = 1;

    wake_up();  
    Serial.println("Wake up finished...");
    Serial.println("nodes: ");
    for (int i = 0;i <NUMBER_OF_NODES ;i++) {
      Serial.print("node: ");Serial.print(nodes[i].node_address);Serial.print(" active: ");Serial.println(nodes[i].active);
    }
    
    delay(1000);
    //calculate lux at 0
    int pwm_value=0,acks=0,light_on=0,light_off=0,sender_id;
    float read_adc = analogRead(A0);
    float Lux0=analogToLux(read_adc),LuxMax;
    Serial.print("lux0: ");Serial.println(Lux0);

    delay(3000);

    for (int i = 0;i < NUMBER_OF_NODES;i++) {
      if(node_address==nodes[i].node_address){
        pwm_value=4095;
        analogWrite(LED_PIN, pwm_value);
        //send message saying the light is turned on
        send_message_k(GAIN_START, send_buffer,0); // send wake up msg

        delay(1000);
        read_adc = analogRead(A0);
        LuxMax=analogToLux(read_adc);
        nodes[i].gain = Get_Gain(Lux0, LuxMax);
        // here recive two acks and
        while(acks<NUMBER_OF_NODES-1){
          if((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK){
            sender_id=can_frame_to_msg( &canMsgRx, recv_buffer );
            if ((recv_buffer[0] == GAIN_ACK))
              acks++;
          }
        }
        
        acks=0;
        pwm_value=0;
        analogWrite(LED_PIN, pwm_value);
        //send message saying the light is turned off
        send_message_k(GAIN_STOP,send_buffer,0); // send wake up msg

      }
      else{
        //wait for message saying the light is turned on
        while(light_on<1){
          if((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK){
            sender_id=can_frame_to_msg( &canMsgRx, recv_buffer );
            if ((recv_buffer[0] == GAIN_START)&&(sender_id==nodes[i].node_address))
              light_on++;
          }
        }
        light_on=0;
        delay(1000);
        read_adc = analogRead(A0);
        LuxMax=analogToLux(read_adc);
        nodes[i].gain = Get_Gain(Lux0, LuxMax);
        //send ack
        send_message_k(GAIN_ACK,send_buffer,0); // send wake up msg
        //wait for message saying the light is turned off
        while(light_off<1){
          if((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK){
            sender_id=can_frame_to_msg( &canMsgRx, recv_buffer );
            if ((recv_buffer[0] == GAIN_STOP)&&(sender_id==nodes[i].node_address))
              light_off++;
          }
        }
        light_off=0;
        delay(500);//dont know if its necessary because if this node is next he could send a message right after
      }
    }
    //Serial.print("My node is: ")Serial.println(node_address);
    for (int i = 0;i < NUMBER_OF_NODES;i++) {
      Serial.print("gain to node: ");Serial.print(nodes[i].node_address);Serial.print(" ");Serial.println(nodes[i].gain,7);
    }
    return;
  }
  int target_node_id = atoi(t);
  
  uint8_t bytes[7];
  float time, disturbance;
  
  // Second token: command letter
  t = strtok(nullptr, del);
  switch(t[0]){
    // set PWM of the LED directly
    case 'u': {
      t = strtok(nullptr, del);
      if(t != nullptr) {
        int val = atoi(t);
        if(val < 0)
          val = 0;
        if(val > 4095)
          val = 4095;
        if(target_node_id == node_address) {
          // Execute locally
          u = val;
          analogWrite(LED_PIN, val);
          Serial.println("ack");
          Serial.print("val: ");
          Serial.println(val);
        } else {
          // Forward the message
          msg_to_bytes_k(target_node_id, bytes, 1, 0);
          msg_to_bytes_k(val, bytes, 2, 1);
          send_message_k(CMD_SET_PWM, bytes, 3);
          Serial.print("Forwarding u: Set PWM to ");
          Serial.print(val);
          Serial.print(" for node ");
          Serial.println(target_node_id);
        }
      }
      break;
    }
    // set reference for control
    case 'r': {
      t = strtok(nullptr, del);
      if(t != nullptr) {
        int val = atoi(t);
        if(target_node_id == node_address) {
          U_ITERATIONS=0;
          r = val;
          // Even if for you, sending the message for synchronization (if needed)
          msg_to_bytes_k(target_node_id, bytes, 1, 0);
          msg_to_bytes_k(val, bytes, 1, 1);
          send_message_k(REF_CHANGE, bytes, 2);
          Serial.println("ack");
        } else {
          msg_to_bytes_k(target_node_id, bytes, 1, 0);
          msg_to_bytes_k(val, bytes, 1, 1);
          send_message_k(REF_CHANGE, bytes, 2);
          if (print_bool) {
              Serial.print("Forwarding r: Set reference to ");
              Serial.print(val);
              Serial.print(" for node ");
              Serial.println(target_node_id);
          }
          u_ff = calculate_u(r, d);
          msg_to_bytes_k( u_ff, bytes, 2, 0);
          send_message_k(U_CALC,bytes,2);
          U_ITERATIONS = 0;
        }
      }
      break;
    }
    // set feedback control
    case 'f': {
      t = strtok(nullptr, del);
      if(t != nullptr) {
        int val = atoi(t);
        if(target_node_id == node_address) {
          control_bool = val;
          Serial.println("ack");
        } else {
          msg_to_bytes_k(target_node_id, bytes, 1, 0);
          msg_to_bytes_k(val, bytes, 1, 1);
          send_message_k(CMD_SET_FB_CTRL, bytes, 2);
          Serial.print("Forwarding f: Set feedback control to ");
          Serial.print(val);
          Serial.print(" for node ");
          Serial.println(target_node_id);
        }
      }
      break;
    }
    // set occupancy state
    case 'a': {
      t = strtok(nullptr, del);
      if(t != nullptr) {
        int val = atoi(t);
        
        if(target_node_id == node_address) {
          my_pid.wp_bol = val;
          Serial.println("ack");
        } else {
          msg_to_bytes_k(target_node_id, bytes, 1, 0);
          msg_to_bytes_k(val, bytes, 1, 1);
          send_message_k(CMD_SET_ANTI_WINDUP, bytes, 2);
          Serial.print("Forwarding a: Set anti-windup to ");
          Serial.print(val);
          Serial.print(" for node ");
          Serial.println(target_node_id);
        }
      }
      break;
    }
    // set anti-windup state
    case 'o': {
      t = strtok(nullptr, del);
      if(t != nullptr) {
        int val = atoi(t);
        if(val < 0)
          val = 0;
        if(val > 1)
          val = 1;
        if(target_node_id == node_address) {
          occupancy_bool = val;
          Serial.println("ack");
        } else {
          msg_to_bytes_k(target_node_id, bytes, 1, 0);
          msg_to_bytes_k(val, bytes, 1, 1);
          send_message_k(CMD_SET_OCCUPANCY, bytes, 2);
          Serial.print("Forwarding o: Set occupancy to ");
          Serial.print(val);
          Serial.print(" for node ");
          Serial.println(target_node_id);
        }
      }
      break;
    }
    // set print enable ('s')
    case 's': {
      t = strtok(nullptr, del);
      char sub = t[0];
      if(target_node_id == node_address) {
        switch(sub){
          case 'y':
            print_lux_bool = 1;
            Serial.println("ack");
            break;
          case 'u':
            print_u_bool = 1;
            Serial.println("ack");
            break;
          default:
            Serial.println("Local: Unknown subcommand for s");
            break;
        }
      } else {
        msg_to_bytes_k(target_node_id, bytes, 1, 0);
        msg_to_bytes_k(sub, bytes, 1, 1);
        send_message_k(CMD_PRINT_ON, bytes, 2);
        Serial.print("Forwarding s: Enable print for node ");
        Serial.println(target_node_id);
      }
      break;
    }
    // set print disable ('S')
    case 'S': {
      t = strtok(nullptr, del);
      char sub = t[0];
      if(target_node_id == node_address) {
        switch(sub){
          case 'y':
            print_lux_bool = 0;
            Serial.println("ack");
            break;
          case 'u':
            print_u_bool = 0;
            Serial.println("ack");
            break;
          default:
            Serial.println("Local: Unknown subcommand for S");
            break;
        }
      } else {
        msg_to_bytes_k(target_node_id, bytes, 1, 0);
        msg_to_bytes_k(sub, bytes, 1, 1);
        send_message_k(CMD_PRINT_OFF, bytes, 2);
        Serial.print("Forwarding S: Disable print for node ");
        Serial.println(target_node_id);
      }
      break;
    }
    // Set lower bound for the occupied state
    case 'O': {
      t = strtok(nullptr, del);
      if(t != nullptr) {
        int val = atoi(t); // Or use atof() if you need float precision
        // Optionally, clamp or validate the value here if required
        if(target_node_id == node_address) {
          lowerBoundOccupied = val;
          Serial.println("ack");
        } else {
          msg_to_bytes_k(target_node_id, bytes, 1, 0);
          msg_to_bytes_k(val, bytes, 2, 1);
          send_message_k(CMD_SET_OCCUPIED_LB, bytes, 3);
          Serial.print("Forwarding O: Set lower bound (occupied) to ");
          Serial.print(val);
          Serial.print(" for node ");
          Serial.println(target_node_id);
        }
      }
      break;
    }

    // Set lower bound for the unoccupied state
    case 'U': {
      t = strtok(nullptr, del);
      if(t != nullptr) {
        int val = atoi(t);
        // Optionally, perform range checking if needed
        if(target_node_id == node_address) {
          lowerBoundUnoccupied = val;
          Serial.println("ack");
        } else {
          msg_to_bytes_k(target_node_id, bytes, 1, 0);
          msg_to_bytes_k(val, bytes, 2, 1);
          send_message_k(CMD_SET_UNOCCUPIED_LB, bytes, 3);
          Serial.print("Forwarding U: Set lower bound (unoccupied) to ");
          Serial.print(val);
          Serial.print(" for node ");
          Serial.println(target_node_id);
        }
      }
      break;
    }

    // Set current energy cost
    case 'C': {
      t = strtok(nullptr, del);
      if(t != nullptr) {
        int val = atoi(t);
        // Optionally, validate the new energy cost if necessary
        if(target_node_id == node_address) {
          energyCost = val;
          Serial.println("ack");
          for(i=0;i<NUMBER_OF_NODES;i++){
            nodes[i].u_opt= 0;
            nodes[i].lambda_k= 0;
            my_lambda=0; 
          }
          send_message_k(LOWER_BOUND_CHANGE,bytes,0); 
          u_opt= compute_u_dual(d);
          //pack message
          msg_to_bytes_k( u_opt, bytes, 2, 0);
          send_message_k(U_OPT_DA,bytes,2); // send u calc msg
          DUAL_ITERATIONS=0;
        } else {
          msg_to_bytes_k(target_node_id, bytes, 1, 0);
          msg_to_bytes_k(val, bytes, 2, 1);
          send_message_k(CMD_SET_ENERGY_COST, bytes, 3);
          Serial.print("Forwarding C: Set energy cost to ");
          Serial.print(val);
          Serial.print(" for node ");
          Serial.println(target_node_id);
        }
      }
      break;
    }
    // commands to get values
    case 'g': {
      t = strtok(nullptr, del);
      char sub = t[0];
      if(target_node_id == node_address) {
        switch(sub){
          case 'u':
            Serial.print("Duty Cycle: ");
            Serial.println(u);
            break;
          // print last minute buffer (if implemented)
          case 'r':
            Serial.print("Reference value: ");
            Serial.println(r);
            break;
          case 'y':
            Serial.print("LUX value: ");
            Serial.println(avg_lux);
            break;
          case 'v':
            Serial.print("Voltage value: ");
            Serial.println(real_voltage);
            break;
          case 'o':
            Serial.print("Occupancy state: ");
            Serial.println(occupancy_bool);
            break;
          case 'a':
            Serial.print("Anti-windup state: ");
            Serial.println(my_pid.wp_bol);
            break;
          case 'f':
            Serial.print("Control state: ");
            Serial.println(control_bool);
            break;
          case 'd': {
            disturbance = lux - G0_true * u / DAC_RANGE;
            Serial.print("External disturbance: ");
            Serial.println(disturbance);
            break;
          }
          case 't':
            time = millis();
            Serial.print("Time since last restart: ");
            Serial.println(time);
            break;
          case 'E':
            Serial.print("Energy Consumption: ");
            Serial.println(Energy);
            break;
          case 'V':
            Serial.print("Average Visibility Error: ");
            Serial.println(v_error);
            break;
          case 'F':
            Serial.print("Average Flicker: ");
            Serial.println(flicker);
            break;
          case 'O':
            Serial.print("Lower bound illuminance (occupied): ");
            Serial.println(lowerBoundOccupied);
            break;   
          case 'U':
            Serial.print("Lower bound illuminance (unoccupied): ");
            Serial.println(lowerBoundUnoccupied);
            break;
          case 'L':
            Serial.print("Current illuminance lower bound: ");
            Serial.println(currentIlluminanceLowerBound);
            break;  
          case 'C':
            Serial.print("Current energy cost: ");
            Serial.println(energyCost);
            break;
          case 'b':
            get_data();
          default:
            Serial.println("Local: Unknown get subcommand.");
            break;
        }
      } else if(sub!='b'){
        msg_to_bytes_k(target_node_id, bytes, 1, 0);
        msg_to_bytes_k(sub, bytes, 1, 1);
        send_message_k(CMD_GET_VALUE, bytes, 2);
        Serial.print("Forwarding g: Get value for node ");
        Serial.println(target_node_id);
      }
      break;
    }
    default:
      Serial.println("Error: Unknown command.");
      break;
  }
}

//read serial input without blocking
//only returns after getting a \n (all the message)
char buf[20];
int readline(int readch, char *buffer, int len) {
  static int pos = 0;
  int rpos;

  if (readch > 0) {
    switch (readch) {
      case '\r': // Ignore CR
        break;
      case '\n': // Return on new-line
        rpos = pos;
        pos = 0;  // Reset position index ready for next time
        return rpos;
      default:
        if (pos < len-1) {
          buffer[pos++] = readch;
          buffer[pos] = 0;
        }
    }
  }
  return 0;
}


void loop() {
  int sender_id;
  uint8_t recv_buffer[8], send_buffer[8]; 
  if(Serial.available()){
    if (readline(Serial.read(), buf, 20) > 0) {
      //Serial.print("You entered: >");
      //Serial.print(buf);
      //Serial.println("<");
      check_command(buf);
    }
  }
  int N=0;
  float e_sum=0,v_sum=0,f_k_sum=0;
  //Serial.println("start...");

  /* DEGBUGGING
  float read_adc = analogRead(A0);
  float lux = analogToLux(read_adc);
  float my_gain;
  Serial.print("read lux: ");Serial.println(lux);
  for(i=0;i<3;i++){
    if(nodes[i].node_address==node_address){
      my_gain=nodes[i].gain;
    }
  }
  Serial.print("expected: ");Serial.println(u*my_gain);
  delay(500);
  Serial.print("u: ");Serial.println(u);
  Serial.print("My gain: ");Serial.println(my_gain, 7);
  */
 curr_time = millis();
 if (curr_time - prev_time > 10) {
   prev_time = curr_time;
   if(occupancy_bool==0){
      if (currentIlluminanceLowerBound!=lowerBoundUnoccupied){
        currentIlluminanceLowerBound=lowerBoundUnoccupied;
        //reset dual parameters
        for(i=0;i<NUMBER_OF_NODES;i++){
          nodes[i].u_opt= 0;
          nodes[i].lambda_k= 0;
          my_lambda=0; 
        }
        send_message_k(LOWER_BOUND_CHANGE,send_buffer,0); 
        u_opt= compute_u_dual(d);
        //pack message
        msg_to_bytes_k( u_opt, send_buffer, 2, 0);
        send_message_k(U_OPT_DA,send_buffer,2); // send u calc msg
        DUAL_ITERATIONS=0;
      }
   }else{
      if  (currentIlluminanceLowerBound!=lowerBoundOccupied){
        currentIlluminanceLowerBound=lowerBoundOccupied;
        //reset dual parameters
        for(i=0;i<NUMBER_OF_NODES;i++){
          nodes[i].u_opt= 0;
          nodes[i].lambda_k= 0;
          my_lambda=0; 
        }
        //ref change
        send_message_k(LOWER_BOUND_CHANGE,send_buffer,0); 
        u_opt= compute_u_dual(d);
        //pack message
        msg_to_bytes_k( u_opt, send_buffer, 2, 0);
        send_message_k(U_OPT_DA,send_buffer,2); // send u calc msg
        DUAL_ITERATIONS=0;
      }
    }
    
    if (U_RECEIVED >= NUMBER_OF_NODES-1) {
      u_ff = calculate_u(r, d);           // calculate your new u based on other nodes' u's
      //Serial.print("U_RECEIVED >= ");Serial.println(u_ff, 9);
      
      //pack message 
      if (U_ITERATIONS < MAX_ITER) {        // set the agreed upon u
        msg_to_bytes_k( u_ff, send_buffer, 2, 0);
        send_message_k(U_CALC,send_buffer,2); // send u calc msg
        //debug
        u_count_sent++;
        //Serial.print("u sent ");Serial.println(u_count_sent);
      }
      U_RECEIVED = 0;
      U_ITERATIONS ++;


    }
    if (U_ITERATIONS == MAX_ITER) {  
      //Serial.print("U_ITERATIONS: ");Serial.println(U_ITERATIONS);
      old_disturbance = d;
      disturbance_change = 1;
      //msg_to_bytes_k( u_ff, send_buffer, 2, 0);
      //send_message_k(U_CALC,send_buffer,0); 
      u_ff_final = u_ff - u_pid;
      //analogWrite(LED_PIN, u);
      //Serial.print("u_ff : ");Serial.println(u_ff);
      float read_adc = analogRead(A0);
      float lux_final = analogToLux(read_adc);
      //Serial.print("Lux: ");Serial.println(lux_final);
      U_ITERATIONS ++;

    }
    if (U_OPT_RECEIVED >= NUMBER_OF_NODES-1) {
      
      my_lambda=compute_l_dual(d);
      float lambda_x_gain;
      int my_lambda_int;
      //pack message 
      if (DUAL_ITERATIONS < MAX_ITER*10) {        // set the agreed upon u

        for(i =0; i < NUMBER_OF_NODES; i++) {
          if (nodes[i].node_address != node_address) {
            my_lambda_int = (int) (nodes[i].gain*my_lambda*1000);
            msg_to_bytes_k( nodes[i].node_address, send_buffer, 1, 0 );
            msg_to_bytes_k( my_lambda_int, send_buffer, 4, 1 );
            send_message_k(LAMBDA_OPT_DA,send_buffer,5); // send u calc msg
            Serial.print("my_lambda_int sent");Serial.println(my_lambda);

          }
        }

        //msg_to_bytes_k( my_lambda_int, send_buffer, 4, 0 );
        //send_message_k(LAMBDA_OPT_DA,send_buffer,4); // send u calc msg
        //debug
        u_count_sent++;
        
      }
      U_OPT_RECEIVED = 0;
    }
    //U_LAMBDA_RECEIVED ++;
    if (U_LAMBDA_RECEIVED >= NUMBER_OF_NODES-1) {
    
      u_opt= compute_u_dual(d);
      //pack message 
      if (DUAL_ITERATIONS < MAX_ITER*10) {        // set the agreed upon u
        msg_to_bytes_k( u_opt, send_buffer, 2, 0);
        send_message_k(U_OPT_DA,send_buffer,2); // send u calc msg
        //debug
        u_count_sent++;
        //Serial.print("u sent ");Serial.println(u_count_sent);
        Serial.print("DUAL_ITERATIONS ");Serial.println(DUAL_ITERATIONS);
      }
      U_LAMBDA_RECEIVED = 0;
      DUAL_ITERATIONS ++;
    }
    if (DUAL_ITERATIONS == MAX_ITER*10) {  
      //Serial.print("U_ITERATIONS: ");Serial.println(U_ITERATIONS);
      old_disturbance = d;
      disturbance_change = 1;
      r=calculate_ref_dual(d);
      Serial.print("DUAL_ITERATIONS final ");Serial.print(r);Serial.print(" ");Serial.println(DUAL_ITERATIONS);
      DUAL_ITERATIONS ++;

    }
    if(control_bool==1){
      u_pid = my_pid.compute_control(r, avg_lux);
      //u = u_ff_final + u_pid;
      u= u_pid;
      //u = u_ff;
      if(u<0){
        u=0;
      }
      else if(u>4095){
        u=4095;
      }
      int pwm = (int)u;
      analogWrite(LED_PIN, pwm);
      for(i=0;i<NUMBER_OF_NODES;i++){
        if(nodes[i].node_address==node_address){
          nodes[i].u = u;
        }
      }
      
      // formatted for serial plotter
      /*
      Serial.print(" ");Serial.println(0);
      Serial.print("L:");Serial.println(avg_lux);
      Serial.print("u:");Serial.println(u);
      Serial.print("r:");Serial.println(r);
      Serial.print("uff_final:");Serial.println(u_ff_final);
      Serial.print("uff:");Serial.println(u_ff);
      */
      /*
      // formatted for matlab
      Serial.print(avg_lux);Serial.print(" ");
      Serial.print(u);Serial.print(" ");
      Serial.print(r);Serial.print(" ");
      Serial.print(d);Serial.print(" ");
      Serial.print(u_ff_final);Serial.print(" ");
      Serial.print(old_disturbance);Serial.print(" ");
      Serial.println(disturbance_change);
      */

    }
    N++;
    lux_saved.push(avg_lux);
    u_saved.push(u/DAC_RANGE);
    r_saved.push(r);
    float t=millis();
    t_saved.push(t);
    //energy
    e_sum=e_sum+(u/DAC_RANGE)*0.01;
    //visbilyty error
    if(r-avg_lux>0){
      v_sum=v_sum + r-avg_lux;
    }
    //flicker
    if(u_saved.size()>2){
      float f_k_1= u_saved[u_saved.size()-1]-u_saved[u_saved.size()-2];
      float f_k_2=u_saved[u_saved.size()-2]-u_saved[u_saved.size()-3];
      if((u_saved[u_saved.size()-1]-u_saved[u_saved.size()-2])*(u_saved[u_saved.size()-2]-u_saved[u_saved.size()-3])<0){
        f_k_sum=f_k_sum+ abs(f_k_1)+ abs(f_k_2);
      }
    }
    Energy=P_max*e_sum;
    v_error=v_sum/N;
    flicker=f_k_sum/N;
    if(print_lux_bool==1){
      Serial.print("lux ");Serial.print(avg_lux);Serial.print(" ");Serial.println(t);
    }
    if(print_u_bool==1){
      Serial.print("u ");Serial.print(u/DAC_RANGE);Serial.print(" ");Serial.println(t);
    }
  }

  /*read messages*/
  while ((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK) {        
    sender_id = can_frame_to_msg( &canMsgRx, recv_buffer );
        
    //Serial.print("recv type: ");Serial.print(recv_buffer[0]);Serial.print(" | recv ack id: ");Serial.print(recv_buffer[1]);Serial.print(" | sender id: ");Serial.println(sender_id);  
    //Serial.println("Reading..");
    /*if (recv_buffer[0] == REF_CHANGE) {
    //Serial.print("REF_CHANGE: ");Serial.print(recv_buffer[1]);Serial.println(recv_buffer[2]);
    }*/
    if ((recv_buffer[0] == U_CALC)) {
      int u_recv;
      //Serial.println("U_CALC");
      for(i=0;i<NUMBER_OF_NODES;i++){
          if(nodes[i].node_address==sender_id){
          int temp =  bytes_to_msg_k(recv_buffer,2, 1);
          //Serial.print("temp: ");Serial.println(temp);
          nodes[i].u =  bytes_to_msg_k(recv_buffer,2, 1);//bytes_to_msg_k(recv_buffer,2, 1);
          u_recv = nodes[i].u;
          //nodes[i].u = recv_buffer[1];
          U_RECEIVED ++;
          //debug
          u_count_recv++;
          }   
      } 
    // Serial.print("u recv ");Serial.print(u_count_recv);Serial.println(u_recv);
    //send message
    }
    else if ((recv_buffer[0] == REF_CHANGE)) {
      //if the reference change is for you, change your reference
      //Serial.println("REF_CHANGE");
      if(recv_buffer[1] == node_address){
          r = recv_buffer[2];
          //Serial.println("REF_CHANGE");

      }
      /*****gready algorithm******/
      u_ff = calculate_u(r, d);
      U_ITERATIONS = 0;
      //pack message 
      msg_to_bytes_k( u_ff, send_buffer, 2, 0);
      send_message_k(U_CALC,send_buffer,2); // send u calc msg

      /*****dual ascent algorithm******/
      /*
      U_ITERATIONS_OPT = 0;
      u_opt=compute_u_dual(d);
      //pack message 
      msg_to_bytes_k( u_opt, send_buffer, 2, 0);
      send_message_k(U_OPT_DA,send_buffer,2); // send u calc msg
      */
    
    }
    if ((recv_buffer[0] == U_OPT_DA)) {
      int u_opt_recv;
      for(i=0;i<NUMBER_OF_NODES;i++){
          if(nodes[i].node_address==sender_id){
          
          nodes[i].u_opt = bytes_to_msg_k(recv_buffer,2, 1);
          u_opt_recv=nodes[i].u_opt;
          U_OPT_RECEIVED ++;
          
          }   
      }
      Serial.print("U_OPT_RECEIVED ");Serial.println(u_opt_recv);
    } 
    if ((recv_buffer[0] == LAMBDA_OPT_DA)) {

      float lambda_test;
      int lambda_k_int;
      if (recv_buffer[1] == node_address) {
        for(i=0;i<NUMBER_OF_NODES;i++){
          if(nodes[i].node_address==sender_id){
          
            lambda_k_int= bytes_to_msg_k(recv_buffer,4, 2);
            nodes[i].lambda_k=(float) lambda_k_int/1000; 
            lambda_test=nodes[i].lambda_k;
            U_LAMBDA_RECEIVED ++;
          
          
          }   
        } 
    
        Serial.print("LAMBDA_OPT_DA ");Serial.println(lambda_test, 9);
      }
      //send message
    }
    else if ((recv_buffer[0] == LOWER_BOUND_CHANGE)) {
      //if the reference change is for you, change your reference
      Serial.println("LOWER_BOUND_CHANGE");
      //reset dual parameters
      for(i=0;i<NUMBER_OF_NODES;i++){
        nodes[i].u_opt= 0;
        nodes[i].lambda_k= 0;
        my_lambda=0; 
      }
      /*****dual ascent algorithm******/
      DUAL_ITERATIONS=0;
      U_ITERATIONS_OPT = 0;
      u_opt=compute_u_dual(d);
      //pack message 
      msg_to_bytes_k( u_opt, send_buffer, 2, 0);
      send_message_k(U_OPT_DA,send_buffer,2); // send u calc msg
      
    
    }
    else if (recv_buffer[0] == CMD){
        //transform recv_buffer[1] into string buff
        //char *t = strtok(buff,del);
        //target_node=atoi(t);
        //if(target_node == node_address){
        //  check_command(buff);
        //}
    }
    switch (recv_buffer[0]) {
		
      case CMD_R: {
        analogWrite(LED_PIN, 0);
        u= 0;
        r=0;
        NUM_ACTIVE_NODES=1;
        for (int i = 1;i < NUMBER_OF_NODES;i++) {
          nodes[i].active = 0;
          nodes[i].node_address = -1;
          
        }
        nodes[0].node_address = node_address;
        nodes[0].active = 1;

        wake_up();  
        Serial.println("Wake up finished...");
        Serial.println("nodes: ");
        for (int i = 0;i <NUMBER_OF_NODES ;i++) {
          Serial.print("node: ");Serial.print(nodes[i].node_address);Serial.print(" active: ");Serial.println(nodes[i].active);
        }
        uint8_t data[1] ,recv_buffer[8], send_buffer[8]; 
        //calculate lux at 0
        delay(1000);
        int pwm_value=0,acks=0,light_on=0,light_off=0,sender_id;
        float read_adc = analogRead(A0);
        float Lux0=analogToLux(read_adc),LuxMax;
        Serial.print("lux0: ");Serial.println(Lux0);
        delay(3000);

        for (int i = 0;i < NUMBER_OF_NODES;i++) {
          if(node_address==nodes[i].node_address){
            pwm_value=4095;
            analogWrite(LED_PIN, pwm_value);
            //send message saying the light is turned on
            send_message_k(GAIN_START, send_buffer,0); // send wake up msg

            delay(1000);
            read_adc = analogRead(A0);
            LuxMax=analogToLux(read_adc);
            nodes[i].gain = Get_Gain(Lux0, LuxMax);
            // here recive two acks and
            while(acks<NUMBER_OF_NODES-1){
              if((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK){
                sender_id=can_frame_to_msg( &canMsgRx, recv_buffer );
                if ((recv_buffer[0] == GAIN_ACK))
                  acks++;
              }
            }
            
            acks=0;
            pwm_value=0;
            analogWrite(LED_PIN, pwm_value);
            //send message saying the light is turned off
            send_message_k(GAIN_STOP,send_buffer,0); // send wake up msg

          }
          else{
            //wait for message saying the light is turned on
            while(light_on<1){
              if((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK){
                sender_id=can_frame_to_msg( &canMsgRx, recv_buffer );
                if ((recv_buffer[0] == GAIN_START)&&(sender_id==nodes[i].node_address))
                  light_on++;
              }
            }
            light_on=0;
            delay(1000);
            read_adc = analogRead(A0);
            LuxMax=analogToLux(read_adc);
            nodes[i].gain = Get_Gain(Lux0, LuxMax);
            //send ack
            send_message_k(GAIN_ACK,send_buffer,0); // send wake up msg
            //wait for message saying the light is turned off
            while(light_off<1){
              if((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK){
                sender_id=can_frame_to_msg( &canMsgRx, recv_buffer );
                if ((recv_buffer[0] == GAIN_STOP)&&(sender_id==nodes[i].node_address))
                  light_off++;
              }
            }
            light_off=0;
            delay(500);//dont know if its necessary because if this node is next he could send a message right after
          }
        }
        //Serial.print("My node is: ")Serial.println(node_address);
        for (int i = 0;i < NUMBER_OF_NODES;i++) {
          Serial.print("gain to node: ");Serial.print(nodes[i].node_address);Serial.print(" ");Serial.println(nodes[i].gain,7);
        }
        break;
      }
      case CMD_SET_PWM: {
        if (recv_buffer[1] == node_address) {
        int val = bytes_to_msg_k(recv_buffer, 2, 2);
        u = val;
        analogWrite(LED_PIN, val);
        Serial.print("CMD_SET_PWM: ");
        Serial.println(val);
        }
        break;
      }

      case CMD_SET_FB_CTRL: {
        if (recv_buffer[1] == node_address) {
        control_bool = recv_buffer[2];
        Serial.print("CMD_SET_FB_CTRL: ");
        Serial.println(control_bool);
        }
        break;
      }

      case CMD_SET_OCCUPANCY: {
        if (recv_buffer[1] == node_address) {
        occupancy_bool = recv_buffer[2];
        Serial.print("CMD_SET_OCCUPANCY: ");
        Serial.println(occupancy_bool);
        }
        break;
      }

      case CMD_SET_ANTI_WINDUP: {
        if (recv_buffer[1] == node_address) {
        my_pid.wp_bol = recv_buffer[2];
        Serial.print("CMD_SET_ANTI_WINDUP: ");
        Serial.println(my_pid.wp_bol);
        }
        break;
      }

      case CMD_PRINT_ON: {
        if (recv_buffer[1] == node_address) {
          switch (recv_buffer[2]) {
            case 'y':
            print_lux_bool = 1;
            Serial.println("CMD_PRINT_ON: LUX ON");
            break;
            case 'u':
            print_u_bool = 1;
            Serial.println("CMD_PRINT_ON: PWM ON");
            break;
          }
        }
        break;
      }

      case CMD_PRINT_OFF: {
        if (recv_buffer[1] == node_address) {
        switch (recv_buffer[2]) {
          case 'y':
          print_lux_bool = 0;
          Serial.println("CMD_PRINT_OFF: LUX OFF");
          break;
          case 'u':
          print_u_bool = 0;
          Serial.println("CMD_PRINT_OFF: PWM OFF");
          break;
        }
        }
        break;
      }
      
      
      // New message for setting lower bound illuminance for occupied state.
      case CMD_SET_OCCUPIED_LB: {
        if (recv_buffer[1] == node_address) {
          int val = bytes_to_msg_k(recv_buffer, 2, 2);
          lowerBoundOccupied = (float)val;
          Serial.print("CMD_SET_OCCUPIED_LB: ");
          Serial.println(lowerBoundOccupied);
        }
        break;
      }
      
      // New message for setting lower bound illuminance for unoccupied state.
      case CMD_SET_UNOCCUPIED_LB: {
        if (recv_buffer[1] == node_address) {
          int val = bytes_to_msg_k(recv_buffer, 2, 2);
          lowerBoundUnoccupied = (float)val;
          Serial.print("CMD_SET_UNOCCUPIED_LB: ");
          Serial.println(lowerBoundUnoccupied);
        }
        break;
      }
      
      // New message for setting the current energy cost.
      case CMD_SET_ENERGY_COST: {
        if (recv_buffer[1] == node_address) {
          int val = bytes_to_msg_k(recv_buffer, 2, 2);
          energyCost = (float)val;
          Serial.print("CMD_SET_ENERGY_COST: ");
          Serial.println(energyCost);
          for(i=0;i<NUMBER_OF_NODES;i++){
            nodes[i].u_opt= 0;
            nodes[i].lambda_k= 0;
            my_lambda=0; 
          }
          send_message_k(LOWER_BOUND_CHANGE,send_buffer,0); 
          u_opt= compute_u_dual(d);
          //pack message
          msg_to_bytes_k( u_opt, send_buffer, 2, 0);
          send_message_k(U_OPT_DA,send_buffer,2); // send u calc msg
          DUAL_ITERATIONS=0;
        }
        break;
      }

      case CMD_GET_VALUE: {
        if (recv_buffer[1] == node_address) {
        uint8_t send_buffer[2]; // send_buffer[0]: node id, send_buffer[1]: value
        int valToSend = 0;
        switch (recv_buffer[2]) {
          case 'u': {
          // Calculate duty cycle percentage as an integer.
          valToSend = u;
          break;
          }
          case 'r': {
          valToSend = r;
          break;
          }
          case 'y': {
          valToSend = (int)avg_lux;
          break;
          }
          case 'v': {
          valToSend = real_voltage;
          break;
          }
          case 'o': {
          valToSend = occupancy_bool;
          break;
          }
          case 'a': {
          valToSend = my_pid.wp_bol;
          break;
          }
          case 'f': {
          valToSend = control_bool;
          break;
          }
          case 'd': {
          // For disturbance, cast the calculated value to an int.
          float disturbance = lux - G0_true * ((float)u / DAC_RANGE);
          valToSend = (int)disturbance;
          break;
          }
          case 't': {
          // Note: millis() returns an unsigned long. Adjust if necessary.
          valToSend = (int)millis();
          break;
          }
          case 'E': {
          valToSend = (int)Energy;
          break;
          }
          case 'V': {
          valToSend = (int)v_error;
          break;
          }
          case 'F': {
          valToSend = (int)flicker;
          break;
          }
          case 'O': {
            // Lower bound illuminance for the occupied state
            valToSend = (int)lowerBoundOccupied;
            break;
          }
          case 'U': {
            // Lower bound illuminance for the unoccupied state
            valToSend = (int)lowerBoundUnoccupied;
            break;
          }
          case 'L': {
            // Current illuminance lower bound
            valToSend = (int)currentIlluminanceLowerBound;
            break;
          }
          case 'C': {
            // Current energy cost
            valToSend = (int)energyCost;
            break;
          }
          default: {
            // Unknown subcommand; you might choose to send an error code.
            break;
          }
        }
        // Pack node_address and value into the send_buffer.
        msg_to_bytes_k(sender_id, send_buffer, 1, 0);
        msg_to_bytes_k(valToSend, send_buffer, 2, 1);
        send_message_k(ACK_CMD_GET_VALUE, send_buffer, 3);
        }
        break;
      }
      case ACK_CMD_GET_VALUE: {
        if (recv_buffer[1] == node_address) {
        int returnedValue = bytes_to_msg_k(recv_buffer, 2, 2);
        Serial.print("ACK_CMD_GET_VALUE received from node ");
        Serial.print(sender_id);
        Serial.print(": Value = ");
        Serial.println(returnedValue);
        }
        break;
      }
	  }
  }
  //Serial.print("U_RECEIVED: ");Serial.println(U_RECEIVED);
  
  float y = analogRead(A0);
  float L = analogToLux(y);

  readBuffer[sampleIndex] = L;
  sampleIndex = (sampleIndex + 1) % NUM_SAMPLES;

  // compute moving average of input reading
  for (int i = 0; i < NUM_SAMPLES; i++) {
    avg_lux += readBuffer[i];
  }
  avg_lux /= NUM_SAMPLES;
  d=avg_lux;
  for(i=0;i<NUMBER_OF_NODES;i++){
    d -= nodes[i].gain*nodes[i].u;
  }
  if(d<0){
    d=0;
  }  
  if (old_disturbance > d) {
    if (old_disturbance - d > MAX_DISTURBANCE){
      msg_to_bytes_k(node_address, send_buffer, 1, 0);
      msg_to_bytes_k(100, send_buffer, 1, 1);
      send_message_k(REF_CHANGE, send_buffer, 2);
      //msg_to_bytes_k( u_ff, send_buffer, 2, 0);
      //send_message_k(U_CALC, send_buffer,2);
      if (disturbance_change) U_ITERATIONS = 0;
      disturbance_change = 0;
    }
  }
  if (old_disturbance < d) {
    if (d - old_disturbance > MAX_DISTURBANCE) {
      msg_to_bytes_k(node_address, send_buffer, 1, 0);
      msg_to_bytes_k(100, send_buffer, 1, 1);
      send_message_k(REF_CHANGE, send_buffer, 2);
      //u_ff = calculate_u(r, d);
      //msg_to_bytes_k( u_ff, send_buffer, 2, 0);
      //send_message_k(U_CALC, send_buffer,2);

      if (disturbance_change) U_ITERATIONS = 0;
      disturbance_change = 0;
    }
  }
}
