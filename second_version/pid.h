#ifndef PID_H
#define PID_H
class pid {
float I, D, Ti, Td,Tt, b, h, y_old, N;
//float I, D, K, Ti, Td, b, h, y_old, N;

public:
int wp_bol{1}, feedback_bool{1},feedforward_bool{0};
float ff_gain{273}, K{150};
explicit pid( float _h, float _K = 1, float b_ = 1,
float Ti_ = 1, float Td_ = 0,float Tt_ = 1, float N_ = 10);
//float Ti_ = 1, float Td_ = 0, float N_ = 10);
~pid() {};
float compute_control( float r, float y);
void housekeep( float r, float y);
};
inline void pid::housekeep( float r, float y ) {
float e = r- y;
I += K*h/Ti*e;
y_old = y;
}
#endif //PID_H