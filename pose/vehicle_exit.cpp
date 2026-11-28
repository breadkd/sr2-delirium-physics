#include "vehicle_exit.hpp"
#include "rig_math.hpp"
#include <limits>

namespace sr2::pose {
namespace {
using namespace detail;
Vec3 pos(const ExitFrame& f) { return read3(f.data()); }
Quat rot(const ExitFrame& f) { return read4(f.data()+3); }
Quat inverse(Quat q) { return {-q.x,-q.y,-q.z,q.w}; }
Quat blend(Quat a, Quat b, float w) {
    float from[4], to[4], out[4];
    write(from,a); write(to,b);
    return blend_rotation(from,to,w,out) ? read4(out) : a;
}
// Each mapped segment follows the corresponding line between two GTA joints.
// Differences in bone roll and arm length between the two rigs stay local.
constexpr std::array<int,21> end_joint{4,2,3,21,5,6,22,9,9,10,11,12,-1,14,15,16,23,18,19,20,24};
int start_joint(int part) { return part == 0 ? 1 : part; }
}

bool VehicleExit::begin(const NmVehicleExits* clips, const Rig& rig, std::span<const float> seated,
                        const ExitFrame& chassis, bool passenger_side) {
    clips_ = nullptr;
    const auto n = rig.names.size();
    if (!clips || !n || rig.hips < 0 || seated.size() != 7*n || rig.parts.size() != n ||
        rig.parents.size() != n || rig.bind_frames.size() != 7*n) return false;
    bones_.fill(-1);
    const auto unturn = inverse(rot(chassis));
    seat_.resize(n);
    local_.resize(n);
    for (std::size_t i=0; i<n; ++i) {
        auto& f = seat_[i];
        const auto p = seated.data()+7*i;
        write(f.data(), rotate(unturn, read3(p)-pos(chassis)));
        write(f.data()+3, compose(unturn,read4(p+3)));
        const int parent = rig.parents[i];
        if (parent >= static_cast<int>(i)) return false;
        if (parent < 0) local_[i] = f;
        else {
            const auto& prev = seat_[parent];
            write(local_[i].data(),rotate(inverse(rot(prev)),pos(f)-pos(prev)));
            write(local_[i].data()+3,compose(inverse(rot(prev)),rot(f)));
        }
        if (rig.parts[i]>=0 && rig.parts[i]<21) bones_[rig.parts[i]]=static_cast<int>(i);
        for (const auto [name,index] : {std::pair{"L-Toe0",21}, {"R-Toe0",22}, {"L-Finger2",23}, {"R-Finger2",24}})
            if (rig.names[i]==name) bones_[index]=static_cast<int>(i);
    }
    for (int p : {0,1,2,3,4,5,6,9,12,14,15,16,18,19,20}) if (bones_[p]<0) return false;
    // Select the original vehicle group's sitting pose closest to this seat.
    float best = std::numeric_limits<float>::infinity();
    for (int group=0; group<4; ++group) {
        const int variant = group*2+int(passenger_side);
        ExitJoints joints;
        float marker{};
        if (nm_vehicle_exit_sample(clips,variant,0,joints.front().data(),25,&marker)!=25 || !(marker>0.f)) continue;
        float score=0.f;
        for (int p : {1,2,4,5,14,15,18,19}) {
            const int child=end_joint[p];
            const auto source=unit(pos(joints[child])-pos(joints[p]));
            const auto target=unit(pos(seat_[bones_[child]])-pos(seat_[bones_[p]]));
            score += 1.f-dot(source,target);
        }
        if (score<best) { best=score; variant_=variant; marker_=marker; first_=joints; }
    }
    if (!std::isfinite(best)) return false;
    clips_=clips;
    return true;
}

bool VehicleExit::sample(const Rig& rig, const ExitFrame& chassis, float seconds, std::span<float> out) const noexcept {
    const auto n=seat_.size();
    ExitJoints joints;
    if (!clips_ || rig.names.size()!=n || out.size()!=7*n ||
        nm_vehicle_exit_sample(clips_,variant_,seconds,joints.front().data(),25,nullptr)!=25) return false;
    const float u=std::clamp(seconds/.12f,0.f,1.f), weight=u*u*(3.f-2.f*u);
    const auto bind = [&](int bone) { return read3(rig.bind_frames.data()+7*bone); };
    for (std::size_t i=0; i<n; ++i) {
        const int parent=rig.parents[i], part=rig.parts[i];
        auto p=pos(seat_[i]);
        auto turn=rot(seat_[i]);
        if (parent>=0) {
            const auto prev=out.data()+7*parent;
            // At release use exactly the offsets that the solver will render.
            const auto offset=pos(local_[i])*(1.f-weight)+(bind(static_cast<int>(i))-bind(parent))*weight;
            p=read3(prev)+rotate(read4(prev+3),offset);
            turn=compose(read4(prev+3),blend(rot(local_[i]),{0,0,0,1},weight));
        }
        if (part>=0 && part<21) {
            const auto delta=compose(rot(joints[part]),inverse(rot(first_[part])));
            auto target=compose(delta,rot(seat_[i]));
            const int tip=end_joint[part], base=start_joint(part);
            if (tip>=0 && bones_[base]>=0 && bones_[tip]>=0) {
                const auto from=rotate(target,bind(bones_[tip])-bind(bones_[base]));
                const auto to=pos(joints[tip])-pos(joints[base]);
                if (length(from)>.005f && length(to)>.005f)
                    target=compose(swing(from,to,{0,0,1}),target);
            }
            // Across the hips fixes yaw/roll. The spine fixes pelvis pitch, which
            // determines whether the shoulder or the flat back meets the road.
            if (part==0 && bones_[7]>=0) {
                const auto axis=unit(pos(joints[4])-pos(joints[1]));
                const auto up=rotate(target,bind(bones_[7])-bind(bones_[0]));
                const auto goal=pos(joints[7])-pos(joints[0]);
                const auto a=unit(up-axis*dot(up,axis)), b=unit(goal-axis*dot(goal,axis));
                if (length(a)>.5f && length(b)>.5f) target=compose(swing(a,b,axis),target);
            }
            turn=blend(rot(seat_[i]),target,weight);
        }
        if (!normalize(turn)) return false;
        write(out.data()+7*i,p);
        write(out.data()+7*i+3,turn);
    }
    const auto hip=pos(seat_[rig.hips])+(pos(joints[0])-pos(first_[0]));
    const auto offset=hip-read3(out.data()+7*rig.hips);
    for (std::size_t i=0;i<n;++i) {
        auto f=out.data()+7*i;
        write(f,pos(chassis)+rotate(rot(chassis),read3(f)+offset));
        write(f+3,compose(rot(chassis),read4(f+3)));
    }
    return true;
}
} // namespace sr2::pose
