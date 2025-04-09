/*
#include <iostream>
#include <vector>
#include <algorithm>
#include <cmath>

struct nodes_struct {
    int node_address;
    bool active;
    float  gain;
    int u;
    flaot lambda;
    float price{0};
};
nodes_struct nodes[3];
int u_opt;
float alpha = 0.005, q; // step size for primal update
int cost{1};

struct Node {
    int id;
    double u_own;
    double u_ant;
    double u_other[2]; // u values from other nodes
    double l_own;
    double price_other;
    double c;
    double k_own;
    double k_other[2];
    double L;
    double d;
    double q;
    double alpha;

    Node(int id, double c, const std::vector<double>& K_row, double d, double L, double q, double alpha)
        : id(id), u_own(0), u_ant(0), u_other(2, 0), l_own(0), price_other(0),
          c(c), k_own(K_row[0]), k_other({K_row[1], K_row[2]}), L(L), d(d), q(q), alpha(alpha) {}
};

int compute_u_dual() {
    // Gradient-based primal update
    double u=cost ;
    for(i=0;i<N_NODES;i++){
        u += -(node[i].lambda * node[i].k) 
    }
    //make the average for better convergence
    u = 0.5 * u + 0.5 * u_opt;
    //check saturation
    if(u>4095)
        u=4095;
    else if(u<0)
        u=0;
    //previous u is now the new u
    u_opt=u;
    return u;
}

float compute_l_dual() {
    // Gradient-based dual update
    double sum=0, lambda ;
    for(i=0;i<N_NODES;i++){
        sum += -(node[i].u * node[i].k) 
    }
    
    lambda= alpha*(sum-d+avg_lux)
    return lambda;
}

double compute_u_3(Node& node) {
    // Gradient-based primal update
    double u = (-node.c + node.l_own * node.k_own + node.price_other) / (2 * node.q);
    u = 0.5 * u + 0.5 * node.u_ant;
    u = std::max(0.0, std::min(100.0, u));
    return u;
}

double compute_l_3(Node& node) {
    double l = node.l_own + node.alpha * (-node.k_own * node.u_own
        - (node.k_other[0] * node.u_other[0] + node.k_other[1] * node.u_other[1])
        - node.d + node.L);
    l = std::max(0.0, l);
    return l;
}

double compute_price_3(const Node& node, int j) {
    return node.l_own * node.k_other[j - 1]; // Extract price for the j-th node
}

int main() {
    // Example initialization for Node 1
    Node node1(1, 1.0, {2.0, 1.0, 0.5}, 30.0, 100.0, 0.015, 0.005);

    // Example usage
    node1.u_own = compute_u_3(node1);
    node1.l_own = compute_l_3(node1);

    std::cout << "Node 1 u_own: " << node1.u_own << std::endl;
    std::cout << "Node 1 l_own: " << node1.l_own << std::endl;

    return 0;
}
    */