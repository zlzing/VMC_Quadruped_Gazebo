#include <cstdlib>
// 使用 ODE 独立测试浮动机身和全部关节，无需启动 gzserver。
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ode/ODEHingeJoint.hh>
#include <tinyxml2.h>
#include <cmath>
#include <cstdio>
#include <string>
#include "feedback.hh"
#include "drive.hh"

class TestHinge : public gazebo::physics::ODEHingeJoint {
public:
    explicit TestHinge(dWorldID world) : ODEHingeJoint(world, {}) {}
    dJointID handle() const { return jointId; }
};
using Element = tinyxml2::XMLElement;
double value(Element *e, const char *name) {
    return e->FirstChildElement(name)->DoubleText();
}
int main(int argc, char **argv) {
    tinyxml2::XMLDocument doc;
    if (argc != 2 || doc.LoadFile(argv[1])) return 1;
    auto dog = doc.RootElement()->FirstChildElement("world")->FirstChildElement("model");
    while (std::string(dog->Attribute("name")) != "Bigdog") dog = dog->NextSiblingElement("model");
    double height;
    sscanf(dog->FirstChildElement("pose")->GetText(), "%*f %*f %lf", &height);
    dInitODE();
    auto world = dWorldCreate();
    dWorldSetGravity(world, 0, 0, -9.81);
    dWorldSetCFM(world, 1e-6);
    dBodyID body[17];
    std::unique_ptr<TestHinge> joint[12];
    dGeomID foot[4];
    auto floor = dCreateBox(0,80,10,.1);
    dGeomSetPosition(floor,0,0,-.05);
    auto group = dJointGroupCreate(0);
    int i = 0;
    for (auto link=dog->FirstChildElement("link"); link; link=link->NextSiblingElement("link"), ++i) {
        auto inert = link->FirstChildElement("inertial");
        auto t = inert->FirstChildElement("inertia");
        double x,y,z,a,cx,cy,cz;
        sscanf(link->FirstChildElement("pose")->GetText(), "%lf %lf %lf %*f %lf", &x,&y,&z,&a);
        sscanf(inert->FirstChildElement("pose")->GetText(), "%lf %lf %lf", &cx,&cy,&cz);
        auto b = body[i] = dBodyCreate(world);
        dMass m;
        dMassSetParameters(&m,value(inert,"mass"),0,0,0,value(t,"ixx"),value(t,"iyy"),
            value(t,"izz"),value(t,"ixy"),value(t,"ixz"),value(t,"iyz"));
        dBodySetMass(b,&m);
        dMatrix3 R;
        dRFromAxisAndAngle(R,0,1,0,a);
        dBodySetRotation(b,R);
        dBodySetPosition(b,x+cx*cos(a)+cz*sin(a),y+cy,height+z-cx*sin(a)+cz*cos(a));
        if (!i) continue;
        int leg=(i-1)/4, axis=(i-1)%4;
        if (axis==3) {
            auto fixed=dJointCreateFixed(world,0);
            dJointAttach(fixed,b,body[i-1]);
            dJointSetFixed(fixed);
            foot[leg]=dCreateSphere(0,.03);
            dGeomSetBody(foot[leg],b);
            dGeomSetOffsetPosition(foot[leg],-cx,-cy,-cz);
        } else {
            auto &hinge=joint[3*leg+axis];
            hinge.reset(new TestHinge(world));
            auto j=hinge->handle();
            dJointAttach(j,b,body[axis ? i-1 : 0]);
            dJointSetHingeAnchor(j,x,y,height+z);
            dJointSetHingeAxis(j,axis==0,axis ? -1 : 0,0);
        }
    }
    // 逐轴扰动关节角，用中心差分验证解析雅可比的每一列。
    for(int l=0;l<4;++l) {
        double q[]={.17,-.25,.34};
        auto leg=kinematics(l,q);
        for(int j=0;j<3;++j) {
            q[j]+=1e-6;
            auto plus=kinematics(l,q).foot;
            q[j]-=2e-6;
            auto minus=kinematics(l,q).foot;
            q[j]+=1e-6;
            if (((plus-minus)*5e5-leg.J[j]).Length()>1e-7) return 9;
        }
    }
    Trot trot;
    double sum=0, peak=0;
    const double start = dBodyGetPosition(body[0])[0];
    double stop = 0;
    // 第 2 秒施加侧向冲量，第 8 秒开始行走，第 14 秒停车，最后检查漂移。
    for (int k=0;k<16000;++k) {
        Feedback s{};
        auto r=dBodyGetRotation(body[0]);
        s.rpy[0]=atan2(r[9],r[10]);
        s.rpy[1]=asin(-r[8]);
        double h=dBodyGetPosition(body[0])[2];
        if (k%500==0) printf("%.2f height %.4f roll %.4f pitch %.4f\n",k*.001,h,s.rpy[0],s.rpy[1]);
        if (!(r[10]>.995 && h>.30 && h<.35)) return 2;
        if (k==2000) dBodyAddForce(body[0],0,1000,0);
        for (int l=0;l<4;++l) {
            dContact c{};
            if (!dCollide(foot[l],floor,1,&c.geom,sizeof(c))) continue;
            c.surface.mu=1;
            c.surface.mode=dContactApprox1;
            dJointAttach(dJointCreateContact(world,group,&c),dGeomGetBody(foot[l]),0);
        }
        for (int n=0;n<12;++n) {
            s.angle[n]=joint[n]->PositionImpl(0);
            s.velocity[n]=joint[n]->GetVelocity(0);
        }
        const double x = dBodyGetPosition(body[0])[0];
        if (k==1900 && std::abs(x-start)>.002) return 6;
        if (k==14000) {
            if (!(x-start>.3)) return 7;
        }
        if (k==15000) stop=x;
        if (k==15999 && std::abs(x-stop)>.002) return 8;
        auto omega = dBodyGetAngularVel(body[0]);
        dVector3 local;
        dBodyVectorFromWorld(body[0],omega[0],omega[1],omega[2],local);
        if (!std::getenv("BIGDOG_TEST_NO_PD"))
            trot.balance(s.rpy[0],s.rpy[1],local[0],local[1]);
        if (k>=8000 && k<14000) {
            double tilt=std::hypot(s.rpy[0],s.rpy[1]);
            sum+=tilt*tilt;
            peak=std::max(peak,tilt);
        }
        if(k==14000) printf("tilt rms %.6f peak %.6f travel %.3f\n",sqrt(sum/6000),peak,x-start);
        trot.advance(k>=8000 && k<14000);
        const auto tau=trot.torques(s);
        for(int n=0;n<12;++n)
            dJointAddHingeTorque(joint[n]->handle(),tau[n]-.05*s.velocity[n]);
        dWorldStep(world,.001);
        dJointGroupEmpty(group);
    }
    for(auto& hinge:joint) hinge.reset();
    for (auto f:foot) dGeomDestroy(f);
    dGeomDestroy(floor);
    dJointGroupDestroy(group);
    dWorldDestroy(world);
    dCloseODE();
}
