#include "mcp2515.h"
#include "pid.h"
pico_unique_board_id_t pico_board_id; // full id
uint8_t node_address; // short id
struct can_frame canMsgTx;
struct can_frame canMsgRx;
int NUM_ACTIVE_NODES = 1;
int lastMsgSent = 0;
unsigned long counter{0};
MCP2515::ERROR err;
unsigned long prev_time = 0;
uint8_t unsigned long time_to_write;
unsigned long write_delay {1000};
const int BUFSZ = 100;
char printbuf[BUFSZ];
MCP2515 can0 {spi0, 17, 19, 16, 18, 10000000};
uint8_t errorFlags;
const int R_FIXED = 10000;
const float Vcc = 3.3;
const float GAMMA = 0.8;
const float b = 1892872.0334405; // b ~ 10^6.277
float Lux0 = 0;
struct nodes_struct {
  int node_address;
  bool active;
  float  gain;
};

nodes_struct nodes[3];

void setup() {
  pico_get_unique_board_id(&pico_board_id);
  node_address = pico_board_id.id[7]; //check
  canMsgTx.can_id = node_address;
  Serial.begin();
  can0.reset();
  can0.setBitrate(CAN_1000KBPS);
  can0.setNormalMode(); //setLoopbackMode()debug
  unsigned long current_time = millis();
  time_to_write = current_time + write_delay;
  nodes[0].node_address = 33;
  nodes[1].node_address = 39;
  nodes[2].node_address = 40;
  nodes[0].active = 0;
  nodes[1].active = 0;  
  nodes[2].active = 0;
  for (int i = 0;i < 3;i++) {
    if(nodes[i].node_address == node_address){
      nodes[i].active = 1;
    }
  }
  wake_up();  
  Serial.println("Wake up finished...");
  Serial.println("nodes: ");
  for (int i = 0;i < 3;i++) {
    Serial.print("node: ");Serial.print(nodes[i].node_address);Serial.print(" active: ");Serial.println(nodes[i].active);
  }
  //calculate lux at 0
  if(node_address==nodes[0].node_address){
    //wait for 2 acks
  }
  else{
    //send ack
  }
}

/*float Get_Gain(Lux0, LuxMax){
  float Gain=(LuxMax-Lux0)/4095.0;
  return Gain;
}*/

//Packs 4 bytes into an unsigned int, currrently not used
uint32_t bytes_to_msg(uint8_t * b) {
  uint32_t b0 {b[0]}, b1 {b[1]},b2 {b[2]},b3 {b[3]};
  return b0 + (b1 << 8) + (b2 << 16) + (b3 << 24);
}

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
  /*Serial.print("sent id: ");Serial.print(node_address);Serial.print(" | sent type ");Serial.print(canMsgTx.data[0]);
  if(m_size>0) {
    Serial.print(" | sent ack id: ");Serial.println(canMsgTx.data[1]);
  }*/  // debugging
  err = can0.sendMessage(&canMsgTx);
  if (err != MCP2515::ERROR_OK) {
      Serial.println("Failed to send message.");
  }
}

float analogToLux(int read_adc) {
  float v_in = (read_adc / 4095.0) * Vcc;
  float r_ldr = R_FIXED * (Vcc/v_in - 1);
  return pow(b / r_ldr, 1.0 / GAMMA);
}

void wake_up(){
  unsigned long send_delay = 2000;
  uint32_t ack_id; 
  unsigned int message_type=0;
  uint8_t wakeUpType = 0,ack_type=1;
  uint8_t data[1] ,recv_buffer[8], send_buffer[8]; 
  int sender_id;
  unsigned long curr_time = millis();
  int NUM_ACKS = 0;
  
  while ((NUM_ACKS < 2) || (NUM_ACTIVE_NODES < 3)) { 
    curr_time = millis();
    if (curr_time - prev_time > send_delay) {
      prev_time = curr_time;
      send_message_k(wakeUpType,send_buffer,0); // send wake up msg
    }
    while ((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK) {        
      sender_id = can_frame_to_msg( &canMsgRx, recv_buffer );
      //Serial.print("recv type: ");Serial.print(recv_buffer[0]);Serial.print(" | recv ack id: ");Serial.print(recv_buffer[1]);Serial.print(" | sender id: ");Serial.println(sender_id);  
      
      if ((recv_buffer[0] == wakeUpType)) {     //if message recv is wakeup type
        Serial.print("recv wakeup from ");Serial.println(sender_id);
        
        for (int i = 0;i < 3;i++) {
          if (nodes[i].node_address == sender_id) {
            if (nodes[i].active == 0) {
              NUM_ACTIVE_NODES ++;
              nodes[i].active = 1; // set node to active
              Serial.print("active ");Serial.println(sender_id);
            }
            msg_to_bytes_k(sender_id, send_buffer, 1, 0);  // send ack msg
            send_message_k(ack_type, send_buffer, 1);           
          }
        }        //Serial.print("recv: ");Serial.print(recv_buffer[0]);Serial.print(" ");Serial.println(recv_buffer[1]);
      }  
      // recv ack meant for me
      else if ((recv_buffer[0] == ack_type) && (recv_buffer[1] == node_address)) {
        for (int i = 0;i < 3;i++) {
          if ((nodes[i].node_address == sender_id)) {
            NUM_ACKS ++;  // inc num_acks
            Serial.print("NUM_ACKS ");Serial.print(NUM_ACKS);Serial.print(" ");Serial.println(sender_id);
          }
        }
      }
      delay(1000);
    }
  }
}

void loop() {
/*
  uint32_t ack_id; 
  unsigned int message_type=0;
  uint8_t wakeUpType = 0,ack_msg=1;
  uint8_t data[1] ,message_recv1[8], message_sent[8]; 
  int sender_id;
  
  //wake_up();
  if(NUM_ACTIVE_NODES < 3) {
    send_message_k(message_type,message_sent,1);
    Serial.print("sending...");Serial.println(NUM_ACTIVE_NODES);

  }
  if ((NUM_ACTIVE_NODES == 3) && (lastMsgSent < 3)) {
        send_message_k(message_type,message_sent,1);
        lastMsgSent ++;
        
      }
  //read message
  while ((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK) {        
    sender_id=can_frame_to_msg( &canMsgRx, message_recv1 );

    //if message recv is wakeup type
    if (message_recv1[0] == wakeUpType) {
      ack_id = sender_id;
      Serial.print("recv1 ");Serial.println(ack_id);

      for (int i = 0;i < 3;i++) {
        if(nodes[i].node_address == ack_id) {
          if(nodes[i].active == 0) {
            NUM_ACTIVE_NODES ++;
            Serial.println("num active");
          }
          nodes[i].active = 1;
          Serial.print("recv");Serial.println(ack_id);
              
            }
          }
        }
        else if(message_recv1[0]== 1){

        }
      }
      
  delay(1);*/
}


// first everyone calculates Lux0 (lux they mesure while everyone is off) use analogToLux()
/*wait for your time loop (3 time loop)
if your time
 go to u=4095
 send message saying you are at 4095
 wait for 2 messeges saying they already calculated the gain
 go to zero
(I forgot but you need to calc your own gain follow the same steps bellow)
else 
 wait for message saying some node is at 4095
 use LuxMax=analogToLux()
 calc the gain with nodes[(node that is active)].gain = Get_Gain(Lux0, LuxMax)
 send that you already already got the gain so the node turns off
*/