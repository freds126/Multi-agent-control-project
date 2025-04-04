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
uint8_t unsigned long time_to_write;
unsigned long write_delay {1000};
const int BUFSZ = 100;
char printbuf[BUFSZ];
MCP2515 can0 {spi0, 17, 19, 16, 18, 10000000};
uint8_t errorFlags;
struct nodes_struct {
  int node_address;
  bool active;
  float  gain;
};

nodes_struct nodes[3];

void setup() {
  pico_get_unique_board_id(&pico_board_id);
  //analogReadResolution(12);
  //analogWriteFreq(3000);
  //analogWriteRange(4095);
  node_address = pico_board_id.id[7]; //check
  canMsgTx.can_id = node_address;
  Serial.begin();
  can0.reset();
  can0.setBitrate(CAN_1000KBPS);
  can0.setNormalMode(); //setLoopbackMode()debug
  unsigned long current_time = millis();
  time_to_write = current_time + write_delay;
  nodes[0].node_address = 39;
  nodes[1].node_address = 40;
  nodes[2].node_address = 33;
  nodes[0].active = 0;
  nodes[1].active = 0;  
  nodes[2].active = 0;
  for (int i = 0;i < 3;i++) {
    if(nodes[i].node_address == node_address){
      nodes[i].active = 1;
    }
  }
  
  
}

uint32_t bytes_to_msg_1(uint8_t  b) {
  uint32_t b0{b};
  return b0;
}
//Packs 4 bytes into an unsigned int
uint32_t bytes_to_msg(uint8_t * b) {
  uint32_t b0 {b[0]}, b1 {b[1]},b2 {b[2]},b3 {b[3]};
  return b0 + (b1 << 8) + (b2 << 16) + (b3 << 24);
}
//Unpacks an unsigned int into its constituting 1 bytes
void msg_to_bytes_1(uint32_t msg, uint8_t * bytes) {
  bytes[0] = msg;
} 
//Unpacks number to k bytes
void msg_to_bytes_k(uint32_t msg, uint8_t * bytes,int n_bytes, int start_index) {
  int k=0;
  for(int i= start_index;i<start_index+n_bytes;i++){
    bytes[i] = (msg >> 8*(k));
  }
} 
//Unpacks an unsigned int into its constituting 4 bytes
void msg_to_bytes(uint32_t msg, uint8_t * bytes) {
  bytes[0] = msg; bytes[1] = (msg >> 8);
  bytes[2] = (msg >> 16); bytes[3] = (msg >> 24);
} 
//Packs the CAN frame contents into an unsigned int
void can_frame_to_msg(can_frame * frm, uint8_t * b ) {
  //uint8_t b[4];
  b[3] = 2; b[2] = frm->can_id;
  b[1] = frm->data[1]; b[0] = frm->data[0];
  //return(b);
}
//Packs the CAN frame contents into an unsigned int
uint32_t can_frame_to_msg2(can_frame * frm) {
  uint8_t b[4];
  b[3] = frm->data[3]; b[2] = frm->data[2];
  b[1] = frm->data[1]; b[0] = frm->data[0];
  return bytes_to_msg(b);
}

void send_message_k(unsigned int message_type, uint8_t* m_bytes, int m_size){
  canMsgTx.can_dlc = m_size;
  //send message
  canMsgTx.data[0] = message_type;

  for(int i=1;i<m_size;i++){
    canMsgTx.data[i]=m_bytes[i];
  }
  
  Serial.print("sent ");Serial.print(node_address);Serial.println(canMsgTx.data[0]);

  err = can0.sendMessage(&canMsgTx);
  if (err != MCP2515::ERROR_OK) {
      Serial.println("Failed to send message.");
  }
}

void send_message(unsigned int message_type,unsigned int m_data, int m_size){
  canMsgTx.can_dlc = m_size;
  //send message
  uint32_t ack_id; 
  //unsigned int message_type=0;
  uint8_t wakeUpType = 0,ack_msg=1;
  uint8_t data[1] ,m_data_bytes[4]; 
  data[0]= message_type;
  if(m_size>5){
    msg_to_bytes(m_data, m_data_bytes);
    for(int i=1;i<m_size;i++){
      canMsgTx.data[i]=m_data_bytes[i-1];
    }
  }
  //msg_to_bytes_1( message_type , data );
  canMsgTx.data[0] = data[0];
  
  Serial.print("sent ");Serial.println(data[0]);

  err = can0.sendMessage(&canMsgTx);
  if (err != MCP2515::ERROR_OK) {
      Serial.println("Failed to send message.");
  }
}
void loop() {

  uint32_t ack_id; 
  unsigned int message_type=0;
  uint8_t wakeUpType = 0,ack_msg=1;
  uint8_t data[1] ,message_recv1[8], message_sent[8]; 
  if(NUM_ACTIVE_NODES < 3) {
    send_message_k(message_type,message_sent,1);
    Serial.print("sending...");Serial.println(NUM_ACTIVE_NODES);

  }
  if ((NUM_ACTIVE_NODES == 3) && (lastMsgSent < 3)) {
        send_message_k(message_type,message_sent,1);
        lastMsgSent ++;
      }
  //read message
  //while(err == MCP2515::ERROR_OK) {

  while ((err = can0.readMessage(&canMsgRx)) == MCP2515::ERROR_OK) {        
    can_frame_to_msg( &canMsgRx, message_recv1 );

    //if message recv is wakeup type
    if (message_recv1[0] == wakeUpType) {
      ack_id = message_recv1[2];
      Serial.print("recv1 ");Serial.println(ack_id);

      for (int i = 0;i < 3;i++) {
        //Serial.println(nodes[i].node_address);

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
      
  delay(1000);
  /*
 for (int i = 0; i < 3; i++) {
    Serial.println(nodes_struct[i].active);
  }

  bool allActive = true;
  for (int i = 0; i < 3; i++) {
    if (!(nodes_struct[i].active & 1)) {  // check LSB is 1
      allActive = false;
      break;
    }
  }

  if (allActive) {
    Serial.println("All nodes active");
  } else {
    Serial.println("Not all nodes active");
  }*/

}
