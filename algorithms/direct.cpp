#include "kmdnsp.hpp"

double disSingle(RoadNetwork *rN,Path pa,Path pb)
{
    double sharedLength = 0;
	
	for(unsigned int i=0;i<pa.nodes.size()-1;i++) {
		Edge e = make_pair(pa.nodes[i],pa.nodes[i+1]);
		if(pb.containsEdge(e))
			sharedLength += rN->getEdgeWeight(pa.nodes[i],pa.nodes[i+1]);
	}
    return 1-(sharedLength/(pa.length+pb.length-sharedLength));
}

double vecDis(RoadNetwork *rN,Path p,vector<Path> vecPaths)
{
    double dis=1;
    vector<Path>::iterator it;
    for(it=vecPaths.begin();it!=vecPaths.end();it++)
    {
        double d = disSingle(rN,p,*it);
        if(d<dis)
        {
            dis=d;
        }
    }
    return dis;
}
vector<Path> DIRECT(RoadNetwork *rN, NodeID source, NodeID target,unsigned int k,double theta,double& lengthTheta,double& resDis)
{
    vector<Path> resPaths;
    vector<Label*> allCreatedLabels;
    vector<int> distances(rN->numNodes, INT_MAX);
    vector<bool> visited(rN->numNodes,false);
    vector<NodeID> preciousNode(rN->numNodes,-1);
    PriorityQueue queue;
	unsigned int count = 0;
    Label *targetLabel= new Label(target, 0);
    distances[target]=0;
    allCreatedLabels.push_back(targetLabel);
    queue.push(targetLabel);

    EdgeList::iterator iterAdj;
    int newLength = 0;

    while (!queue.empty()) {
        Label* curLabel = queue.top();
        queue.pop();
        if (visited[curLabel->node_id])
            continue;
        
        visited[curLabel->node_id] = true;
        count++;
        
        if(count == rN->numNodes)
        {
        	break;
        }
        else {
            for (iterAdj = rN->adjListInc[curLabel->node_id].begin(); iterAdj != rN->adjListInc[curLabel->node_id].end(); iterAdj++) {
                newLength = curLabel->length + iterAdj->second;
                if(distances[iterAdj->first]>newLength&&!visited[iterAdj->first])
                {
                    Label* newlabel = new Label(iterAdj->first, newLength, curLabel);
                    queue.push(newlabel);
                    distances[iterAdj->first]=newLength;
                    preciousNode[iterAdj->first]=curLabel->node_id;
                	allCreatedLabels.push_back(newlabel);
                }
            }
        }
    }
    for(unsigned int i=0;i<allCreatedLabels.size();i++)
    	delete allCreatedLabels[i];
    if(preciousNode[source]==-1)
    {
        return resPaths;
    }
    Path shortestPath;
    NodeID i=source;
	while(i!=-1) 
    {
        shortestPath.nodes.push_back(i);
        i=preciousNode[i];
    }
    shortestPath.length = distances[source];
    lengthTheta= (theta+1)*shortestPath.length;//the thera of path length
    resPaths.push_back(shortestPath);
    vector<Path> NSP;
    while(resPaths.size()<k)
    {
        Path prePath = resPaths[resPaths.size()-1];
        for(i=0;i<prePath.nodes.size()-1;i++)
        {
            Path partPath;
            partPath.nodes.assign(prePath.nodes.begin(), prePath.nodes.begin() + i+1);
            partPath.length = rN->getlength(partPath);
            NodeID nowNode = prePath.nodes[i];
            NodeID aviodNode = prePath.nodes[i+1];
            EdgeList::iterator itern;
            for(itern=rN->adjListOut[nowNode].begin(); itern != rN->adjListOut[nowNode].end(); itern++) 
            {
                NodeID noden=itern->first;
                if(noden==aviodNode)
                {
                    continue;
                }
                Path devPath1;
                devPath1.nodes=partPath.nodes;
                if(!visited[noden]|| partPath.length+rN->adjListOut[nowNode][noden]+distances[noden] > lengthTheta)
                {
                    continue;
                }
                devPath1.length = partPath.length+rN->adjListOut[nowNode][noden]+distances[noden];
                NodeID itNoden = noden;
                while (itNoden!=-1)
                {
                    devPath1.nodes.push_back(itNoden);
                    itNoden=preciousNode[itNoden];
                }
                if(devPath1.judgeSimple())
                {
                    NSP.push_back(devPath1);
                }

                EdgeList::iterator iternn;
                for(iternn=rN->adjListOut[noden].begin(); iternn != rN->adjListOut[noden].end(); iternn++) 
                {
                    NodeID nodenn=iternn->first;
                    if(nodenn==nowNode)
                    {
                        continue;
                    }
                    else
                    {
                        Path devPath2;
                        devPath2.nodes=partPath.nodes;
                        devPath2.nodes.push_back(noden);
                        if(!visited[nodenn]|| partPath.length+rN->adjListOut[nowNode][noden]+rN->adjListOut[noden][nodenn]+distances[nodenn] > lengthTheta)
                        {
                            continue;
                        }
                        devPath2.length = partPath.length+rN->adjListOut[nowNode][noden]+rN->adjListOut[noden][nodenn]+distances[nodenn];
                        while (nodenn!=-1)
                        {
                            devPath2.nodes.push_back(nodenn);
                            nodenn=preciousNode[nodenn];
                        }
                        if(devPath2.judgeSimple())
                        {
                            NSP.push_back(devPath2);
                        }
                    }
                }
            }
        }

        int inCount = 0;
        vector<bool> inResPath(NSP.size(), false);
        for (int numi = 0; numi < NSP.size(); numi++) {
            for (const Path& rp : resPaths) {
                if (NSP[numi] == rp) 
                {
                    inResPath[numi] = true;
                    inCount++;
                    break;
                }
            }
        }
        if(inCount==NSP.size())
        {
            return resPaths;
        }
        double maxDis=-1;
        int maxDisIndex=-1;
        for (int numi= 0; numi < NSP.size(); numi++) {
            if (!inResPath[numi]) 
            {
                double curDis = vecDis(rN,NSP[numi],resPaths);
                if(curDis>maxDis)
                {
                    maxDis=curDis;
                    maxDisIndex=numi;
                }
                
            }
        }
        //add path to P-kMDNSP
        resPaths.push_back(NSP[maxDisIndex]);
        if(maxDis<resDis)
        {
            resDis=maxDis;
        }
        //cout << resDis << endl;
    }
    return resPaths;
}
