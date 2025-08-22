// route_planner.cpp
#include <bits/stdc++.h>
using namespace std;

struct Edge { int to; double w; };
struct Node { int id; double lat, lon; string name; };

class Graph {
public:
    vector<Node> nodes;
    vector<vector<Edge>> adj;
    Graph(size_t n=0): nodes(n), adj(n) {}
    void add_edge(int u, int v, double w){ adj[u].push_back({v,w}); }
};

// Haversine distance (used for A*)
double hav(double la1,double lo1,double la2,double lo2){
    constexpr double R=6371.0;
    auto rad=[](double d){return d*M_PI/180.0;};
    double dlat=rad(la2-la1), dlon=rad(lo2-lo1);
    double a=sin(dlat/2)*sin(dlat/2)+cos(rad(la1))*cos(rad(la2))*sin(dlon/2)*sin(dlon/2);
    return 2*R*atan2(sqrt(a), sqrt(1-a));
}

// Path reconstruction
vector<int> build_path(vector<int>& parent, int t){
    vector<int> path;
    for(int v=t; v!=-1; v=parent[v]) path.push_back(v);
    reverse(path.begin(), path.end());
    return path;
}

// Dijkstra
vector<int> dijkstra(const Graph& g, int s, int t, double &dist){
    int n=g.nodes.size();
    vector<double> d(n,1e18); vector<int> p(n,-1);
    priority_queue<pair<double,int>,vector<pair<double,int>>,greater<>> pq;
    d[s]=0; pq.push({0,s});
    while(!pq.empty()){
        auto [du,u]=pq.top(); pq.pop();
        if(du!=d[u]) continue;
        if(u==t) break;
        for(auto e:g.adj[u]) if(d[e.to]>du+e.w){
            d[e.to]=du+e.w; p[e.to]=u; pq.push({d[e.to],e.to});
        }
    }
    dist=d[t];
    return build_path(p,t);
}

// Bellman-Ford
bool bellman(const Graph& g, int s, int t, double& dist, vector<int>& path){
    int n=g.nodes.size();
    vector<double> d(n,1e18); vector<int> p(n,-1);
    d[s]=0;
    for(int i=0;i<n-1;i++) for(int u=0;u<n;u++) for(auto e:g.adj[u])
        if(d[u]+e.w<d[e.to]){ d[e.to]=d[u]+e.w; p[e.to]=u; }
    for(int u=0;u<n;u++) for(auto e:g.adj[u]) if(d[u]+e.w<d[e.to]) return false;
    dist=d[t]; path=build_path(p,t); return true;
}

// Floyd-Warshall
vector<vector<double>> floyd(const Graph& g){
    int n=g.nodes.size();
    vector<vector<double>> d(n, vector<double>(n,1e18));
    for(int i=0;i<n;i++) d[i][i]=0;
    for(int u=0;u<n;u++) for(auto e:g.adj[u]) d[u][e.to]=e.w;
    for(int k=0;k<n;k++) for(int i=0;i<n;i++) for(int j=0;j<n;j++)
        if(d[i][k]+d[k][j]<d[i][j]) d[i][j]=d[i][k]+d[k][j];
    return d;
}

// A*
vector<int> astar(const Graph& g, int s, int t, double &dist){
    int n=g.nodes.size();
    vector<double> gval(n,1e18), fval(n,1e18);
    vector<int> p(n,-1);
    auto h=[&](int u){ return hav(g.nodes[u].lat,g.nodes[u].lon,g.nodes[t].lat,g.nodes[t].lon); };
    gval[s]=0; fval[s]=h(s);
    using P=pair<double,int>; priority_queue<P,vector<P>,greater<>> pq; pq.push({fval[s],s});
    while(!pq.empty()){
        auto [f,u]=pq.top(); pq.pop();
        if(u==t){ dist=gval[t]; return build_path(p,t); }
        for(auto e:g.adj[u]){
            double ng=gval[u]+e.w;
            if(ng<gval[e.to]){
                gval[e.to]=ng; fval[e.to]=ng+h(e.to); p[e.to]=u;
                pq.push({fval[e.to],e.to});
            }
        }
    }
    dist=1e18; return {};
}

// Demo Main
int main(){
    ios::sync_with_stdio(false); cin.tie(nullptr);
    int n,m; cin>>n>>m; Graph g(n);
    for(int i=0;i<n;i++){ g.nodes[i].id=i; g.nodes[i].lat=0; g.nodes[i].lon=0; g.nodes[i].name=to_string(i);} // dummy
    for(int i=0;i<m;i++){ int u,v; double w; cin>>u>>v>>w; g.add_edge(u,v,w); g.add_edge(v,u,w); }
    int src,dst; cin>>src>>dst;
    double dist; auto path=dijkstra(g,src,dst,dist);
    cout<<"Dijkstra Distance: "<<dist<<"\nPath: "; for(int v:path) cout<<v<<" "; cout<<"\n";
    path=astar(g,src,dst,dist);
    cout<<"A* Distance: "<<dist<<"\nPath: "; for(int v:path) cout<<v<<" "; cout<<"\n";
    return 0;
}
