#include "pid.h"
pid::pid( float _h, float _K, float b_,
    float Ti_, float Td_, float Tt_, float N_)
    //float Ti_, float Td_, float N_)
    // member variable initialization list
    : h {_h}, K {_K}, b {b_}, Ti {Ti_}, Td {Td_}, Tt {Tt_},
    //: h {_h}, K {_K}, b {b_}, Ti {Ti_}, Td {Td_}, 
    N {N_}, I {0.0}, D {0.0}, y_old{0.0}
 { } // should check arguments validity
float pid::compute_control( float r, float y ) {
 float P = K*(b*r-y);
 float ad = Td/(Td+N*h);
 float bd = Td*K*N/(Td+N*h);
 float bi= K*h/Ti;
 float ao =h/Tt;
 
 //I=I +Kold*(bold*r-q)-K*(b*r-y);
 D = ad*D-bd*(y-y_old);
 //float u = P+I+D;
 float v = P+I;
 float u = P+I;
 float ff= ff_gain*r;
 v= (P+I)*feedback_bool +ff*feedforward_bool ;
 u =(P+I)*feedback_bool +ff*feedforward_bool ;
 if( u < 0 ) u = 0;
 if( u > 4095 ) u = 4095;
 if(wp_bol==0){
  float e = r- y;
  I += K*h/Ti*e;
 }
 else{
  I=I+bi*(r-y)+ao*(u-v);
 }
 y_old = y;

 return u;
}
