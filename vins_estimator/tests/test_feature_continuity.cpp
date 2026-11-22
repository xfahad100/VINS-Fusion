#include "../src/estimator/feature_manager.h"
#include <cassert>
using Frame=std::map<int,std::vector<std::pair<int,Eigen::Matrix<double,7,1>>>>;
static Frame frame(int time,bool target) {
    Frame result;
    for (int id : {7,99}) {
        if (id==7 && !target) continue;
        Eigen::Matrix<double,7,1> p;
        p << time*.01+id*.001,.1,1,320,200,0,0;
        result[id].emplace_back(0,p);p[0]-=.025;
        result[id].emplace_back(1,p);
    }
    return result;
}
static FeaturePerId &target(FeatureManager &manager) {
    for (auto &track : manager.feature) if (track.feature_id==7) return track;
    assert(false);return manager.feature.front();
}
int main() {
    NUM_OF_CAM=2;STEREO=1;MIN_PARALLAX=.02;
    Eigen::Matrix3d rotations[WINDOW_SIZE+1];for(auto &r:rotations)r.setIdentity();
    FeatureManager continuous(rotations),dropout(rotations);
    for(int i=0;i<5;++i) {
        continuous.addFeatureCheckParallax(i,frame(i,true),0);
        dropout.addFeatureCheckParallax(i,frame(i,i!=1),0);
    }
    assert(target(continuous).start_frame==0 && target(continuous).endFrame()==4);
    assert(target(continuous).feature_per_frame.size()==5);
    // Returned frame 2 starts a new segment; it must never masquerade as frame 1.
    assert(target(dropout).start_frame==2 && target(dropout).endFrame()==4);
    assert(target(dropout).feature_per_frame.size()==3);
    assert(dropout.getCorresponding(0,1).size()==1); // continuous anchor only
    assert(dropout.getFeatureCount()==1);           // resumed target not yet mature
    dropout.addFeatureCheckParallax(5,frame(5,true),0);
    assert(target(dropout).endFrame()==5 && dropout.getFeatureCount()==2);
    FeatureManager sliding(rotations);
    for(int i=0;i<10;++i) sliding.addFeatureCheckParallax(i,frame(i,true),0);
    sliding.addFeatureCheckParallax(10,frame(10,false),0);
    sliding.removeBack();
    assert(target(sliding).endFrame()==8);
    sliding.addFeatureCheckParallax(10,frame(11,true),0);
    assert(target(sliding).start_frame==10 && target(sliding).feature_per_frame.size()==1);
    sliding.removeBack();
    assert(target(sliding).start_frame==9 && target(sliding).endFrame()==9);
    FeatureManager front(rotations);
    for(int i=0;i<=10;++i) front.addFeatureCheckParallax(i,frame(i,true),0);
    front.removeFront(10);
    assert(target(front).endFrame()==9);
    front.addFeatureCheckParallax(10,frame(11,false),0);front.removeFront(10);
    front.addFeatureCheckParallax(10,frame(12,true),0);
    assert(target(front).start_frame==10 && target(front).feature_per_frame.size()==1);
}
