#include <iostream>
#include <fstream>
#include <chrono>
#include <boost/regex.hpp>
#include <boost/algorithm/string.hpp>

#include "algorithms/kmdnsp.hpp"

using namespace std;


double overlapEPaths(RoadNetwork *rN, Path &path1, Path &path2);
double ComDivE(RoadNetwork *rN, vector<Path> res);
double overlapVPaths(Path &path1, Path &path2);
double ComDivV(vector<Path> res);
int shortDistance(RoadNetwork *rN, NodeID source, NodeID target);
double ComDR(RoadNetwork *rN,NodeID source, NodeID target,vector<Path> res);
double ComPathBS(RoadNetwork *rN,Path &path);
double ComBS(RoadNetwork *rN,vector<Path> res);
int ComMinLength(RoadNetwork *rN,Path &path);
double ComLO(RoadNetwork *rN,vector<Path> res);



int main(int argc, char **argv) {
    string graphFile = "";
    unsigned int k = 0;
    double theta = -1;
    string algo = "";
    RoadNetwork *rN = 0;
    
    NodeID source = 0, target = 100;
           	   	       	   	
   	int opt = -1;
	while ((opt = getopt(argc, argv, "f:s:t:k:y:")) != -1) {
		switch(opt) {
			case 'f':
				graphFile = string(optarg);
				break;
			case 's':
				source = stoi(string(optarg));
				break;
			case 't':
				target = stoi(string(optarg));
				break;
			case 'k':
				k = stoi(string(optarg));
				break;
			case 'y':
				theta = stof(string(optarg));
				break;
		}
	}
	
	if(graphFile == "" ) {
    	cerr << "Wrong arguments. Define graph file correctly." << endl;
    	exit(1);
    }
	if(source == target) {
    	cerr << "Source and target are the same node" << endl;
    	exit(2);
    }
    
	if(k < 1) {
    	cerr << "Define k between [1,+inf)" << endl;
    	exit(3);
    }
	if(theta <= 0) {
    	cerr << "Define theta greater than 0" << endl;
    	exit(4);
    }

    cout << "[LOG] Network: " << graphFile << endl;
    cout << "[LOG] Source node: " << source << endl;
    cout << "[LOG] Target node: " << target << endl;
    cout << "[LOG] Number of paths k: " << k << endl;
    cout << "[LOG] Length threshold theta: " << theta << endl;
	cout << "[LOG] Algorithm: direct" << endl;
    
    vector<Path> result;
	double lengthTheta=0;
	double resDis=1;

	auto start = std::chrono::high_resolution_clock::now();
	// Loading road network
    rN = new RoadNetwork(graphFile.c_str());
    result = DIRECT(rN,source,target,k,theta,lengthTheta,resDis);
	auto end = std::chrono::high_resolution_clock::now();
	auto us = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
	cout << "耗时: " << us.count() << " us" << endl;

	double DivE=ComDivE(rN, result);
	std::cout << "边差异度DivE: " << DivE << std::endl;
	double DivV=ComDivV(result);
	std::cout << "节点差异度DivV: " << DivV << std::endl;

	double DR=ComDR(rN,source,target,result);
	std::cout << "长度比DR: " << DR << std::endl;

	double BS=ComBS(rN,result);
	std::cout << "有界拉伸BS: " << BS << std::endl;

	double LO=ComLO(rN,result);
	std::cout << "局部最优性LO: " << LO << std::endl;

    
    if(result.size()==0)
	{
		printf("一共输出 0 条路径\n");
	}
	else
	{
		printf("一共输出 %d 条路径\n",result.size());
		for(int i=0;i<result.size();i++)
		{
			printf("第 %d 条路径,Length: %d\n",i+1,result[i].length);
			printf("[%d",result[i].nodes[0]);
			for(int j=1;j<result[i].nodes.size();j++)
			{
				printf(",%d",result[i].nodes[j]);
			}
			printf("]\n");
		}
	}
    delete rN;
    return 0;
}


double overlapEPaths(RoadNetwork *rN, Path &path1, Path &path2) {
	double sharedLength = 0;
	
	for(unsigned int i=0;i<path1.nodes.size()-1;i++) {
		Edge e = make_pair(path1.nodes[i],path1.nodes[i+1]);
		if(path2.containsEdge(e))
			sharedLength += rN->getEdgeWeight(path1.nodes[i],path1.nodes[i+1]);
	}
    return sharedLength/(path1.length+path2.length-sharedLength);
}


double ComDivE(RoadNetwork *rN, vector<Path> res) {
	double SimE = 0;
	for(int i=0;i<res.size();i++)
	{
		for (int j = i+1; j<res.size(); j++)
		{
			double nowS = overlapEPaths(rN,res[i],res[j]);
			if(nowS>SimE)
			{
				SimE=nowS;
			}
		}
	}
    return 1-SimE;
}


double overlapVPaths(Path &path1, Path &path2) {
	double sharedVertex = 0;
	
	for(unsigned int i=0;i<path1.nodes.size();i++) {
		for(unsigned int j=0;j<path2.nodes.size();j++)
		{
			if(path1.nodes[i]==path2.nodes[j])
			{
				sharedVertex++;
			}
		}
	}
	return sharedVertex/(path1.nodes.size()+path2.nodes.size()-sharedVertex);
}


double ComDivV(vector<Path> res) {
	double SimV = 0;
	for(int i=0;i<res.size();i++)
	{
		for (int j = i+1; j<res.size(); j++)
		{
			double nowS = overlapVPaths(res[i],res[j]);
			if(nowS>SimV)
			{
				SimV=nowS;
			}
		}
	}
    return 1-SimV;
}


int shortDistance(RoadNetwork *rN, NodeID source, NodeID target) 
{
    PriorityQueue queue;
    vector<int> distances(rN->numNodes, INT_MAX);
    vector<bool> visited(rN->numNodes);
    distances[target]=0;
    vector<Label*> allCreatedLabels;
    Label* srcLabel = new Label(target, 0);
    queue.push(srcLabel);
    allCreatedLabels.push_back(srcLabel);
    
    while (!queue.empty()) {
        Label* curLabel = queue.top();
        queue.pop();
        
        if (visited[curLabel->node_id])
            continue;
        
        visited[curLabel->node_id] = true;
        
        if (curLabel->node_id == source) 
		{ // Destination has been found
			int result = curLabel->length;
            for (Label* label : allCreatedLabels)
                delete label;
            return result;
        }

        for (auto& edge : rN->adjListInc[curLabel->node_id]) {
            int newLength = curLabel->length + edge.second;
            if (distances[edge.first] > newLength) {
                distances[edge.first] = newLength;
                Label* label = new Label(edge.first, newLength, curLabel);
                queue.push(label);
                allCreatedLabels.push_back(label);
            }
        }
    }
    
    for (Label* label : allCreatedLabels)
        delete label;
    
    return -1;
}


double ComDR(RoadNetwork *rN,NodeID source, NodeID target,vector<Path> res)
{
	double sumLength=0;
	for(int i=0;i<res.size();i++)
	{
		sumLength+=res[i].length;
	}
	if(res.size()>0)
	{
		int shortDis= shortDistance(rN,source,target);
		return sumLength/(1.0*res.size()*shortDis);
	}
	return 1;
}


double ComPathBS(RoadNetwork *rN,Path &path)
{
	double pBS=1;
	for(int i=0;i<path.nodes.size();i++)
	{
		int length=0;
		for (int j = i+1; j < path.nodes.size(); j++)
		{
			length+=rN->adjListOut[path.nodes[j-1]][path.nodes[j]];
			int shortDis = shortDistance(rN,path.nodes[i],path.nodes[j]);
			double partBS=1.0*length/shortDis;
			//cout << path.nodes[i] << "," << path.nodes[j] << "\t"<< length << "," << shortDis << "\t" << partBS << endl;
			if(partBS>pBS)
			{
				pBS=partBS;
			}
		}
		
	}
	return pBS;
}

double ComBS(RoadNetwork *rN,vector<Path> res)
{
	double BS=1;
	for(int i=0;i<res.size();i++)
	{
		double pathBS = ComPathBS(rN,res[i]);
		//cout << pathBS << endl;
		//cout << endl;
		if(pathBS>BS)
		{
			BS=pathBS;
		}
	}
	return BS;
}


int ComMinLength(RoadNetwork *rN,Path &path)
{
	int lPath=INT_MAX;
	for(int i=0;i<path.nodes.size();i++)
	{
		int length=0;
		for (int j = i+1; j < path.nodes.size(); j++)
		{
			length+=rN->adjListOut[path.nodes[j-1]][path.nodes[j]];
			int shortDis = shortDistance(rN,path.nodes[i],path.nodes[j]);
			if(length>shortDis)
			{
				if(length<lPath)
				{
					lPath=length;
				}
			}
		}
	}
	return lPath;
}

double ComLO(RoadNetwork *rN,vector<Path> res)
{
	if(res.size()==0)
	{
		return -1;
	}
	int spLength = shortDistance(rN,res[0].nodes[0],res[0].nodes[res[0].nodes.size()-1]);
	int minS=INT_MAX;
	bool optimal = true;
	for(int i=0;i<res.size();i++)
	{
		if(res[i].length!=spLength)
		{
			optimal=false;
		}
		int minLength = ComMinLength(rN,res[i]);
		if(minS>minLength)
		{
			minS = minLength;
		}
	}
	if(optimal)
	{
		return -1.0;
	}
	return 1.0*minS/spLength;
}
