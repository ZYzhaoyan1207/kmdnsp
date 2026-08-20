
#include <algorithm>
#include "../model/graph.hpp"


class Label {
public:
    NodeID node_id;
    int length;
    int lowerBound;
    Label* previous;
    
    Label(NodeID node_id, double length) {
        this->node_id = node_id;
        this->length = length;
        this->previous = NULL;
        this->lowerBound = 0;
    };
    
    Label(NodeID node_id, double length, Label* previous) {
        this->node_id = node_id;
        this->length = length;
        this->previous = previous;
        this->lowerBound = 0;
    };
    
    Label(NodeID node_id, double length, int lowerBound) {
        this->node_id = node_id;
        this->length = length;
        this->previous = NULL;
        this->lowerBound = lowerBound;
    };
    
    Label(NodeID node_id, double length, int lowerBound, Label* previous) {
        this->node_id = node_id;
        this->length = length;
        this->previous = previous;
        this->lowerBound = lowerBound;
    };
};

class MyComparator {
    bool reverse;
public:
    MyComparator(const bool& revparam=false) {
    	reverse=revparam;
    }
    bool operator() (const Label* lhs, const Label* rhs) const {
        return (lhs->length>rhs->length);
    }
};

typedef priority_queue<Label*,std::vector<Label*>,MyComparator> PriorityQueue;
vector<Path> DIRECT(RoadNetwork *rN, NodeID source, NodeID target,unsigned int k,double theta,double& lengthTheta,double& resDis);