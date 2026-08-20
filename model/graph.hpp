#include <iostream>
#include <fstream>
#include <queue>
#include <unordered_set>
#include <unordered_map>
#include <vector>
#include <algorithm>

#include <boost/functional/hash.hpp>

using namespace std;

typedef unsigned int NodeID;
typedef pair<NodeID,NodeID> Edge;

typedef unordered_map<NodeID,int> EdgeList;

class Path {
public:
	vector<NodeID> nodes;
	int length;
	
	Path() {
		length = 0;
	}
	bool containsEdge(Edge e);
	bool containsNode(NodeID n);
	bool judgeSimple();
};

class RoadNetwork {
public:
    unsigned int numNodes;
    unsigned int numEdges;
   	vector<EdgeList> adjListOut;
   	vector<EdgeList> adjListInc;
   	   
    RoadNetwork(const char *filename);
    int getEdgeWeight(NodeID lnode, NodeID rnode);
    void print();
    RoadNetwork(){};
    ~RoadNetwork();
    
    EdgeList ougoingEdgesOf(NodeID);
    EdgeList incomingEdgesOf(NodeID);
	int getlength(Path path);
};

// This is to ensure that edges are considered in a bidirectional fashion for the computation of the overlap.
bool operator==(const Edge& le, const Edge& re);

bool operator==(const Path& lp, const Path& rp);