#include "real_home.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace coarm7_vr_controller {
namespace {
struct Input {
  int64_t home_id=5, stamp=5;
  void next() { stamp+=5000000; home_id=stamp; }
  RealHome::Arms home{true,true};
  RealHome::Axis home_position{};
  Input() {
    for (int i=0;i<14;++i) home_position[i]=kHomeDegrees[i]*std::acos(-1.)/180.;
  }
};
using V=RealHome::V;
using Result=RealHome::Result;
struct ReturnTest: testing::Test {
  Input f;
  RealHome h;
  RealHome::Arms allowed{true,true}, tracking{};
  V pos=V(14), vel=V(14), q=V(14), dq=V(14);
  ReturnTest() {
    h.configure(V(14,-3.),V(14,3.),V(14,3.56),V(14,kOsAccel));
    h.reset(4);
  }
  Result tick(bool fresh=true) { return h.step(f,fresh,allowed,pos,vel,q,dq,tracking); }
};

TEST_F(ReturnTest, DualPresetAndRamp) {
  EXPECT_DOUBLE_EQ(f.home_position[4], std::acos(-1.)/2.);
  EXPECT_DOUBLE_EQ(f.home_position[11], -std::acos(-1.)/2.);
  for (int t=0;t<2000;++t) {
    const auto prev=dq;
    pos=q;
    ASSERT_EQ(tick(),Result::moving);
    for (int i=0;i<14;++i) {
      EXPECT_LE(std::abs(q[i]-pos[i]),.005*1.2+1.e-10);
      EXPECT_LE(std::abs(dq[i]-prev[i]),.005*2.4+1.e-9);
      EXPECT_LE(std::abs(q[i]),std::abs(f.home_position[i])+1.e-10);
    }
    if (!h.running()) break;
  }
  ASSERT_FALSE(h.running());
  for (int i=0;i<14;++i) {
    EXPECT_NEAR(q[i],f.home_position[i],1.e-10);
    EXPECT_NEAR(dq[i],0.,1.e-9);
  }
  EXPECT_EQ(tick(),Result::idle);
}
TEST_F(ReturnTest, RejectOtherSideAndNonPreset) {
  allowed[1]=false;
  EXPECT_FALSE(approved_home(f,allowed));
  EXPECT_EQ(tick(),Result::idle);
  f.next();
  f.home[1]=false;
  f.home_position[4]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(tick(),Result::idle);
  f.next();
  f.home_position[4]=1.57;
  EXPECT_EQ(tick(),Result::idle);
  f.next();
  f.home_position[4]=std::acos(-1.)/2.;
  ASSERT_EQ(tick(),Result::moving);
  EXPECT_GT(q[4],0.);
  EXPECT_EQ(q[11],0.);
}
TEST_F(ReturnTest, StaleLeaseCannotRestart) {
  ASSERT_EQ(tick(),Result::moving);
  EXPECT_EQ(tick(false),Result::idle);
  EXPECT_FALSE(h.running());
  dq.assign(14,0.);
  tracking={};
  EXPECT_EQ(tick(),Result::idle);
  f.next();
  ASSERT_EQ(tick(),Result::moving);
  f.home_id=0;
  EXPECT_EQ(tick(),Result::idle);
  EXPECT_FALSE(h.running());
}
// Peak measured speed per control tick (microradians/s) in the two
// interrupted starts in real-fz727d4t. The renewal cadence here is synthetic.
TEST_F(ReturnTest, RightEncoderDitherAtRequest) {
  f.home={false,true};
  const int samples[] = {-2712,-2830,-2378,-1941,-1719,-1864};
  for (int i=0;i<6;++i) {
    if (i==3) f.stamp+=15000000;
    vel[9]=samples[i]*1.e-6;
    ASSERT_EQ(tick(),i<5 ? Result::waiting : Result::moving);
    if (i<5) {
      EXPECT_FALSE(h.running());
      EXPECT_EQ(q,V(14));
      EXPECT_EQ(dq,V(14));
      EXPECT_EQ(tracking,RealHome::Arms{});
    }
  }
  EXPECT_EQ(tracking,f.home);
  EXPECT_LT(q[11],0.);
  EXPECT_DOUBLE_EQ(q[4],0.);
  EXPECT_LE(std::abs(dq[11]),2.4*kTick+1.e-10);
}
TEST_F(ReturnTest, LeftEncoderDitherAtRequest) {
  f.home={true,false};
  const int samples[] = {2322,3180,3958,3885,3240,2244,1234,-665,-600};
  for (int i=0;i<9;++i) {
    if (i==3 || i==6) f.stamp+=15000000;
    vel[5]=samples[i]*1.e-6;
    ASSERT_EQ(tick(),i<8 ? Result::waiting : Result::moving);
  }
  EXPECT_EQ(tracking,f.home);
  EXPECT_GT(q[4],0.);
  EXPECT_DOUBLE_EQ(q[11],0.);
}
TEST_F(ReturnTest, MustRenewAfterLastUnsettledSample) {
  vel[0]=.002;
  ASSERT_EQ(tick(),Result::waiting);
  f.stamp+=10000000;
  vel[0]=0.;
  for (int i=0;i<2;++i) ASSERT_EQ(tick(),Result::waiting);
  vel[13]=-.002;
  ASSERT_EQ(tick(),Result::waiting);
  vel[13]=0.;
  for (int i=0;i<4;++i) ASSERT_EQ(tick(),Result::waiting);
  EXPECT_EQ(q,V(14));
  f.stamp+=25000000;
  EXPECT_EQ(tick(),Result::moving);
}
TEST_F(ReturnTest, ExpiryAndCancellationConsumeSettlingId) {
  vel[0]=.003;
  ASSERT_EQ(tick(),Result::waiting);
  EXPECT_EQ(tick(false),Result::idle);
  vel[0]=0.;
  f.stamp+=15000000;
  EXPECT_EQ(tick(),Result::idle);

  f.next();
  vel[0]=.003;
  ASSERT_EQ(tick(),Result::waiting);
  const auto id=f.home_id;
  f.home_id=0;
  EXPECT_EQ(tick(),Result::idle);
  f.home_id=id;
  f.stamp+=15000000;
  vel[0]=0.;
  EXPECT_EQ(tick(),Result::idle);
  f.next();
  EXPECT_EQ(tick(),Result::moving);
}
TEST_F(ReturnTest, SettlingTimeoutCannotBeExtendedByRenewals) {
  vel[0]=.003;
  for (int i=0;i<20;++i) {
    f.stamp=f.home_id+5000000*(i/3*3);
    ASSERT_EQ(tick(),Result::waiting);
  }
  vel[0]=0.;
  EXPECT_EQ(tick(),Result::idle);
  f.stamp+=15000000;
  EXPECT_EQ(tick(),Result::idle);
  f.next();
  vel[0]=.003;
  ASSERT_EQ(tick(),Result::waiting);
  f.stamp+=100000000;
  EXPECT_EQ(tick(),Result::idle);
  vel[0]=0.;
  EXPECT_EQ(tick(),Result::idle);
  EXPECT_EQ(q,V(14));
}
TEST_F(ReturnTest, NoQueuedReplacementOrChangedGoal) {
  vel[0]=.003;
  ASSERT_EQ(tick(),Result::waiting);
  f.next();
  vel[0]=0.;
  EXPECT_EQ(tick(),Result::idle);
  EXPECT_EQ(tick(),Result::idle);
  f.next();
  vel[0]=.003;
  ASSERT_EQ(tick(),Result::waiting);
  vel[0]=0.;
  f.home_position[4]+=.005;
  EXPECT_EQ(tick(),Result::idle);
  f.home_position[4]=std::acos(-1.)/2.;
  EXPECT_EQ(tick(),Result::idle);
  f.next();
  vel[0]=.003;
  ASSERT_EQ(tick(),Result::waiting);
  allowed[1]=false;
  EXPECT_EQ(tick(),Result::idle);
  allowed[1]=true;
  vel[0]=0.;
  EXPECT_EQ(tick(),Result::idle);
  EXPECT_EQ(q,V(14));
}
TEST_F(ReturnTest, MotionOrInvalidFeedbackRejectsWithoutRetry) {
  for (int fault=0;fault<6;++fault) {
    f.next();
    vel[0]=.003;
    ASSERT_EQ(tick(),Result::waiting);
    f.stamp+=15000000;
    vel[0]=0.;
    switch (fault) {
      case 0: vel[13]=-.01; break;
      case 1: dq[13]=.001; break;
      case 2: vel[13]=std::numeric_limits<double>::quiet_NaN(); break;
      case 3: pos[13]=std::numeric_limits<double>::quiet_NaN(); break;
      case 4: tracking[1]=true; break;
      case 5: q[13]=.001; break;
    }
    EXPECT_EQ(tick(),Result::idle);
    q[13]=vel[13]=pos[13]=dq[13]=0.;
    tracking={};
    EXPECT_EQ(tick(),Result::idle);
  }
  EXPECT_EQ(q,V(14));
}
TEST_F(ReturnTest, FrozenJointCannotBuildUnlimitedLead) {
  for (int t=0;t<250;++t) {
    ASSERT_EQ(tick(),Result::moving);
    EXPECT_LT(std::abs(q[4]),kFollowError);
  }
  EXPECT_NEAR(dq[4],0.,1.e-9);
}
TEST(RealMotion, SlowDriveDoesNotThrottleOtherArm) {
  V q(14), dq(14), measured(14), a(14,kOsAccel), next(14), speed(14);
  for (int i=0;i<100;++i) {
    speed[0]=std::min(2.,dq[0]+.25);
    speed[7]=.2;
    measured[7]=q[7];
    for (int j=0;j<14;++j) next[j]=q[j]+kTick*speed[j];
    ASSERT_GE(bound_lead(q,dq,measured,a,next,speed),0.);
    EXPECT_LE(std::abs(speed[0]-dq[0]),kTick*kOsAccel+1.e-8);
    EXPECT_NEAR(speed[7],.2,1.e-10);
    EXPECT_LT(next[0],kFollowError);
    q=next; dq=speed;
  }
  EXPECT_NEAR(q[0],kPlanLead,1.e-8);
  measured[0]=-.01;
  EXPECT_LT(bound_lead(q,dq,measured,a,next,speed),0.);
}
TEST(RealMotion, ReversalReservesOnlyUnacknowledgedExtrema) {
  PendingFeedback pending;
  V q(14), measured(14);
  pending.observe(q,measured);
  q[0]=.018; q[7]=.015; measured[7]=q[7];
  pending.observe(q,measured);
  q[0]=.004; q[7]=.004; measured[7]=q[7];
  pending.observe(q,measured);
  EXPECT_NEAR(pending.error(0,q[0],-1.),-.014,1.e-12);
  EXPECT_NEAR(pending.error(0,q[0],+1.),.004,1.e-12);
  EXPECT_DOUBLE_EQ(pending.error(7,q[7],-1.),0.);
  measured[0]=.018;
  pending.observe(q,measured);
  measured[0]=q[0];
  pending.observe(q,measured);
  EXPECT_DOUBLE_EQ(pending.error(0,q[0],-1.),0.);
  pending.reset();
  pending.observe(q,q);
  EXPECT_DOUBLE_EQ(pending.error(0,q[0],1.),0.);
}
TEST(RealMotion, BoundedReversalsWithDelayedFeedback) {
  for (int lag : {1,2,4,8,12,16,24}) {
    PendingFeedback pending;
    V q(14), dq(14), a(14,kOsAccel), next(14), speed(14);
    std::vector<V> fifo(lag,V(14));
    for (int t=0;t<2000;++t) {
      const auto& m=fifo[t%lag];
      pending.observe(q,m);
      for (int i=0;i<14;++i) {
        const double request=((t/(11+i))%2==0 ? 2.5 : -2.5);
        speed[i]=std::clamp(request,dq[i]-a[i]*kTick,dq[i]+a[i]*kTick);
        next[i]=q[i]+kTick*speed[i];
      }
      ASSERT_GE(bound_lead(q,dq,m,a,next,speed,&pending),0.) << "lag="<<lag<<" t="<<t;
      for (int i=0;i<14;++i) {
        ASSERT_LE(std::abs(next[i]-m[i]),kFollowError);
        ASSERT_LE(std::abs(speed[i]-dq[i]),a[i]*kTick+1.e-8);
      }
      fifo[t%lag]=next;
      q=next; dq=speed;
    }
  }
}
TEST_F(ReturnTest, StationaryEncoderDitherDoesNotBreakTheRamp) {
  for (int t=0;t<120;++t) {
    pos[4]=(t%2 ? -1. : 1.)*5.e-5;
    ASSERT_EQ(tick(),Result::moving) << "t=" << t;
    EXPECT_LE(std::abs(q[4]-pos[4]),kFollowError);
  }
}
TEST(RealMotion, FixedEncoderDitherKeepsHardBound) {
  V q(14), dq(14), a(14,kOsAccel), m(14), next(14), speed(14);
  for (int t=0;t<120;++t) {
    m[0]=(t%2 ? -1. : 1.)*5.e-5;
    speed[0]=dq[0]+a[0]*kTick;
    next[0]=q[0]+kTick*speed[0];
    ASSERT_GE(bound_lead(q,dq,m,a,next,speed),0.) << "t=" << t;
    ASSERT_LE(std::abs(next[0]-m[0]),kFollowError);
    ASSERT_LE(std::abs(speed[0]-dq[0]),a[0]*kTick+1.e-8);
    q=next; dq=speed;
  }
}
TEST(RealMotion, StallWatchNeedsContinuousEvidence) {
  StallWatch w;
  for (int i=0;i<29;++i) ASSERT_FALSE(w.update(1,.0395,0.));
  ASSERT_FALSE(w.update(1,.0395,.01));
  for (int i=0;i<29;++i) ASSERT_FALSE(w.update(1,.0395,0.));
  ASSERT_FALSE(w.update(2,.0395,0.));
  EXPECT_TRUE(w.update(1,.0395,0.));
  EXPECT_FALSE(w.update(1,.02,0.));
}
}  // namespace
}  // namespace coarm7_vr_controller
