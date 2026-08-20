#include "graph.hpp"


bool Path::containsEdge(Edge e) {
    bool res = false;
    
	for(unsigned int i=0;i<this->nodes.size()-1;i++) {
		if(this->nodes[i] == e.first && this->nodes[i+1] == e.second) {
			res = true;
			break;
		}
	}
	
    return res;
}

bool Path::containsNode(NodeID n) {
    vector<NodeID>::iterator it = this->nodes.begin();
    for (; it < this->nodes.end(); it++)
    {
        if(*it==n)
        {
            return true;
        }
    }
    return false;
}


bool Path::judgeSimple() 
{
    for (int i = 0; i < this->nodes.size(); i++)
    {
        for (int j = i+1; j < this->nodes.size(); j++)
        {
            if(this->nodes[i]==this->nodes[j])
            {
                return false;
            }
        }
        
    }
    return true;
}

RoadNetwork::RoadNetwork(const char *filename) {
    
    FILE *fp;
    NodeID lnode, rnode;
    int w;

    fp = fopen(filename, "r");
    fscanf(fp, "%u %u\n", &this->numNodes, &this->numEdges);
    this->adjListOut = vector<EdgeList>(this->numNodes);
    this->adjListInc = vector<EdgeList>(this->numNodes);
    
    while (fscanf(fp, "%u %u %d\n", &lnode, &rnode, &w) != EOF) {
        this->adjListOut[lnode].insert(make_pair(rnode, w));
        this->adjListInc[rnode].insert(make_pair(lnode, w));
    }
    fclose(fp);
}

int RoadNetwork::getEdgeWeight(NodeID lnode, NodeID rnode) {
    return this->adjListOut[lnode][rnode];
}

RoadNetwork::~RoadNetwork() {
    this->adjListOut.clear();
   	this->adjListInc.clear();
}


int RoadNetwork::getlength(Path path)
{
    if(path.nodes.size()<=1)
    {
        return 0;
    }
    int sumLen=0;
    for(int n=0;n<path.nodes.size()-1;n++)
    {
        sumLen = sumLen + this->adjListOut[path.nodes[n]][path.nodes[n+1]];
    }
    return sumLen;
}

bool operator==(const Path& lp, const Path& rp) {
	if(lp.nodes.size() != rp.nodes.size())
    {
        return false;
    }
	for(int i=0;i<lp.nodes.size();i++) {
		if(lp.nodes[i] != rp.nodes[i])
			return false;
	}
    return true;
}