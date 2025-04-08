#include "mcp2515.h"
#include "pid.h"
#include "message_protocol.h"
#include <CircularBuffer.hpp>
#define NUMBER_OF_NODES 2

pico_unique_board_id_t pico_board_id; // full id
uint8_t node_address; // short id
struct can_frame canMsgTx;
struct can_frame canMsgRx;
int NUM_ACTIVE_NODES = 1;
unsigned long counter{0};
MCP2515::ERROR err;
unsigned long prev_time = 0;
uint8_t unsigned long time_to_write;
unsigned long write_delay {1000};
const int BUFSZ = 100;
char printbuf[BUFSZ];
MCP2515 can0 {spi0, 17, 19, 16, 18, 10000000};
uint8_t errorFlags;
const int DAC_RANGE=4096;
const int writeFreq = 30000;
const int LED_PIN=15;
int u = 0;
int u_ff = 0;
int U_ITERATIONS=0;
int U_RECEIVED = 0;
int MAX_ITER=10;

struct nodes_struct {
  int node_address;
  bool active;
  float  gain;
  int u;
};
nodes_struct nodes[NUMBER_OF_NODES];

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
pid my_pid {0.01, 150, 1.1 , 0.25 ,0,0.2};
int r {0};
/*************************************************************************************** */

/*calculates the PWM needed to reach the reference based on the other luminaires
(greedy algorithm)*/
int calculate_u(int r, float d){
  int i,u=0;
  float my_gain=0;
  //u1(i) = (r1 - d1)/k11 - k12*u2(i-1)/k11 - k13*u3(i-1)/k11;
  for(i=0;i<NUMBER_OF_NODES;i++){
    if(nodes[i].node_address==node_address){
      my_gain=nodes[i].node_address;
      u+= (r - d);
    }
    else{
      u+= nodes[i].gain * nodes[i].u;
    }
  }
  u=u/my_gain;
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
  Serial.print("My node is: ");Serial.println(node_address);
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
  if (message_type == REF_CHANGE) {
    Serial.print("sent id: ");Serial.print(node_address);Serial.print(" | sent type ");Serial.print(canMsgTx.data[0]);
    if(m_size>0) {
      Serial.print(" | sent ack id: ");Serial.println(canMsgTx.data[1]);
    }  // debugging
  }
  err = can0.sendMessage(&canMsgTx);
  if (err != MCP2515::ERROR_OK) {
      Serial.println("Failed to send message.");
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
    if (curr_time - prev_time > send_delay) {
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

      //delay(100);  // brief pause after message handling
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


void wake_up_old(){
  unsigned long send_delay = 1000;
  uint32_t ack_id; 
  unsigned int message_type=0;
  uint8_t recv_buffer[8], send_buffer[8]; 
  int sender_id;
  unsigned long curr_time = millis();
  int NUM_ACKS = 0;
  //send_message_k(WAKEUP_M,send_buffer,0); // send wake up msg

  
  while ((NUM_ACKS < NUMBER_OF_NODES-1) || (NUM_ACTIVE_NODES < NUMBER_OF_NODES)) { 
    curr_time = millis();
    if (curr_time - prev_time > send_delay) {
      prev_time = curr_time;
      send_message_k(WAKEUP_M,send_buffer,0); // send wake up msg
      delay(100);
    }
    while ((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK) {   
    
      sender_id = can_frame_to_msg( &canMsgRx, recv_buffer );
      Serial.print("recv_buf ");Serial.print(recv_buffer[0]); Serial.print(" ");Serial.println(recv_buffer[1]);
      Serial.print("NUM_ACKS: ");Serial.println(NUM_ACKS);
      Serial.println("nodes: ");
      for (int i = 0;i <NUMBER_OF_NODES ;i++) {
        Serial.print("node: ");Serial.print(nodes[i].node_address);Serial.print(" active: ");Serial.println(nodes[i].active);
      }
      //Serial.print("recv type: ");Serial.print(recv_buffer[0]);Serial.print(" | recv ack id: ");Serial.print(recv_buffer[1]);Serial.print(" | sender id: ");Serial.println(sender_id);  
      
      if ((recv_buffer[0] == WAKEUP_M)) {     //if message recv is wakeup type
        Serial.print("recv wakeup from ");Serial.println(sender_id);
       
        for (int i = 0;i < NUMBER_OF_NODES;i++) {
          if (nodes[i].node_address == sender_id)
            break;
          if (nodes[i].node_address == -1) {
            nodes[i].node_address=sender_id;
            if (nodes[i].active == 0) {
              NUM_ACTIVE_NODES ++;
              nodes[i].active = 1; // set node to active
              Serial.print("active ");Serial.println(sender_id);
            }
            send_message_k(WAKEUP_M, send_buffer, 0);     
            delay(200);        
            msg_to_bytes_k(sender_id, send_buffer, 1, 0);  // send ack msg
            //Serial.print("send buffer: ");Serial.print(send_buffer[0]);Serial.print(" ");Serial.println(send_buffer[1]);
            send_message_k(ACK_M, send_buffer, 1); 
            break;          
          }
        }        //Serial.print("recv: ");Serial.print(recv_buffer[0]);Serial.print(" ");Serial.println(recv_buffer[1]);
      }  
      // recv ack meant for me
      else if ((recv_buffer[0] == ACK_M) && (recv_buffer[1] == node_address)) {
        Serial.print("sender_id ");Serial.println(sender_id);
        for (int i = 0;i < NUMBER_OF_NODES;i++) {
          if ((nodes[i].node_address == sender_id)) {
            NUM_ACKS ++;  // inc num_acks
            Serial.print("NUM_ACKS ");Serial.print(NUM_ACKS);Serial.print(" ");Serial.println(sender_id);
          }
        }
      }
      delay(1000);
    }
  }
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

//Executes commands specified by the user
//write the n
void check_command(char* buff){
  const char *del=" ";
  char *t = strtok(buff,del);
  int target_node_id = atoi(t);
  uint8_t bytes[7];
  float time,disturbance;

  /*target_node=atoi(t);
  if(target_node != node_address){
    //msg_to_string();
    //send_message_k(CMD, buff,strlen(buff)); // You'll need to implement this
    return;
  }*/
  t=strtok(nullptr,del);
  switch(t[0]){
    //set PWM of the LED directly
    case 'u':
      t=strtok(nullptr,del);
      if(t != nullptr){
        int val= atoi(t);
        if(val<0)
        val=0;
        if(val>4095)
        val=4095;
        u=val;
        analogWrite(LED_PIN, val);
        Serial.println("ack");
        Serial.print("val: ");Serial.println(val);
      }
      break;
    //set reference for control
    case 'r':
      t=strtok(nullptr,del);
      if(t != nullptr){
        int val= atoi(t);
        //Serial.println("ack");
        
        if(t != nullptr){
          if(target_node_id== node_address){
            r = val;
            //even if the ref change is for you, send the message
            msg_to_bytes_k( target_node_id, bytes, 1, 0);
            msg_to_bytes_k( val, bytes, 1, 1);
            Serial.print(bytes[0]);Serial.print(" ");Serial.print(bytes[1]);
            send_message_k( REF_CHANGE,bytes,2);
          }
          else{
            msg_to_bytes_k( target_node_id, bytes, 1, 0);
            msg_to_bytes_k( val, bytes, 1, 1);
            Serial.print(bytes[0]);Serial.print(" ");Serial.print(bytes[1]);
            send_message_k( REF_CHANGE,bytes,2);
          }
          Serial.println("ack");
        }
      }
      break;
    //set feedback control
    case 'f':
      t=strtok(nullptr,del);
      if(t != nullptr){
        int val= atoi(t);
        control_bool=val;
        Serial.println("ack");
      }
      break;
    //set occupancy state
    case 'o':
      t=strtok(nullptr,del);
      if(t != nullptr){
        int val= atoi(t);
        val= atoi(t);
        if(val<0)
        val=0;
        if(val>1)
        val=1;
        my_pid.wp_bol=val;
        Serial.println("ack");
      }
      break;
    //set occupancy state
    case 'a':
      t=strtok(nullptr,del);
      if(t != nullptr){
        int val= atoi(t);
        if(val<0)
        val=0;
        if(val>1)
        val=1;
        occupancy_bool=val;
        Serial.println("ack");
      }
      break;
    case 's':
      t=strtok(nullptr,del);
      switch(t[0]){
        case 'y':
          print_lux_bool=1;
          Serial.println("ack");
          break;
        case 'u':
          print_u_bool=1;
          Serial.println("ack");
          break;
      }
      break;
    case 'S':
      t=strtok(nullptr,del);
      switch(t[0]){
        case 'y':
          print_lux_bool=0;
          Serial.println("ack");
          break;
        case 'u':
          print_u_bool=0;
          Serial.println("ack");
          break;
      }
      break;
    //commands to get values
    case 'g':
      t=strtok(nullptr,del);
      if(t != nullptr){
        switch(t[0]){
          case 'u':
            Serial.print("Duty Cycle: "); Serial.print(u/DAC_RANGE*100);
            break;
          //print last minute buffer
          case 'b':
            //get_data();
            break;
          case 'r':
            Serial.print("Reference value: "); Serial.println(r);
            break;
          case 'y':
            Serial.print("LUX value: "); Serial.println(lux);
            break;
          case 'v':
            Serial.print("Voltage value: "); Serial.println(real_voltage);
            break;
          case 'o':
            Serial.print("Occupancy state: "); Serial.println(occupancy_bool);
            break;
          case 'a':
            Serial.print("Anti-windup state: "); Serial.println(my_pid.wp_bol);
            break;
          case 'f':
            Serial.print("Control state: "); Serial.println(control_bool);
            break;
          case 'd':
            disturbance=lux-G0_true*u/DAC_RANGE;
            Serial.print("External disturbance: "); Serial.println(disturbance);
            break;
          case 't':
            time=millis();
            Serial.print("Time since last restart: "); Serial.println(time);
            break;
          case 'E':
            Serial.print("Energy Consuption: "); Serial.println(Energy);
            break;
          case 'V':
            Serial.print("Average Visibility Error: "); Serial.println(v_error);
            break;
          case 'F':
            Serial.print("Average Flicker: "); Serial.println(flicker);
            break;
        }
      }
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
  if (readline(Serial.read(), buf, 20) > 0) {
    Serial.print("You entered: >");
    Serial.print(buf);
    Serial.println("<");
    check_command(buf);
  }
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

  /*read messages*/
  while ((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK) {        
      sender_id = can_frame_to_msg( &canMsgRx, recv_buffer );
      //Serial.print("recv type: ");Serial.print(recv_buffer[0]);Serial.print(" | recv ack id: ");Serial.print(recv_buffer[1]);Serial.print(" | sender id: ");Serial.println(sender_id);  
      //Serial.println("Reading..");
      if (recv_buffer[0] == REF_CHANGE) {
        Serial.print("REF_CHANGE: ");Serial.print(recv_buffer[1]);Serial.println(recv_buffer[2]);
      }
      if ((recv_buffer[0] == U_CALC)) {
        
        for(i=0;i<NUMBER_OF_NODES;i++){
          if(nodes[i].node_address==sender_id){
            nodes[i].gain = recv_buffer[1];
            U_RECEIVED ++;
          }   
        } 
        //send message
      }
      else if ((recv_buffer[0] == REF_CHANGE) ) {
         
        float d = 0;
        u_ff = calculate_u(r, d);
        Serial.println("REF_CHANGE");
        //pack message 
        msg_to_bytes_k( u_ff, send_buffer, 2, 0);
        send_message_k(U_CALC,send_buffer,2); // send u calc msg
        //if ref change is for you, change your reference
        if(recv_buffer[1] == node_address){
          r = recv_buffer[2];
        }
      }
      else if (recv_buffer[0] == CMD){
          //transform recv_buffer[1] into string buff
          //char *t = strtok(buff,del);
          //target_node=atoi(t);
          //if(target_node == node_address){
          //  check_command(buff);
          //}
      }
  }
  //Serial.print("U_RECEIVED: ");Serial.println(U_RECEIVED);
  if (U_RECEIVED >= NUMBER_OF_NODES) {
    u_ff = calculate_u(r, 0);           // calculate your new u based on other nodes' u's
    U_ITERATIONS ++;
    U_RECEIVED = 0;
    //pack message 
    msg_to_bytes_k( u_ff, send_buffer, 2, 0);
    send_message_k(U_CALC,send_buffer,2); // send u calc msg
    delay(50);
  }
  //Serial.print("U_ITERATIONS: ");Serial.println(U_ITERATIONS);
  if (U_ITERATIONS > MAX_ITER) {        // set the agreed upon u
    u = u_ff;
    U_ITERATIONS = 0;
    Serial.print("u : ");Serial.println(u);
  }
}