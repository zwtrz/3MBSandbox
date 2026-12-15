#include "world_network.hpp"
#include "building_grammar.hpp"

#include <algorithm>
#include <cmath>
#include <list>
#include <mutex>
#include <numbers>
#include <queue>
#include <unordered_map>

namespace cg::net {
namespace {

constexpr float pi = std::numbers::pi_v<float>;
constexpr float roadSurface = .022f;
constexpr float spacing = 2.f;
constexpr int samples = 16;
constexpr int coordinateBias = 1 << 21;

constexpr std::uint64_t terrainStream = 0x5445525241494E31ULL;
constexpr std::uint64_t netFieldStream = 0x4E45544649454C44ULL;
constexpr std::uint64_t netPortStream = 0x4E4554504F525431ULL;
constexpr std::uint64_t netSettleStream = 0x4E45545345545431ULL;
constexpr std::uint64_t netLotStream = 0x4E45544C4F543031ULL;
constexpr std::uint64_t netTreeStream = 0x4E45545452454531ULL;

std::uint64_t mix64(std::uint64_t v) {
    v += 0x9E3779B97F4A7C15ULL;
    v = (v ^ (v >> 30)) * 0xBF58476D1CE4E5B9ULL;
    v = (v ^ (v >> 27)) * 0x94D049BB133111EBULL;
    return v ^ (v >> 31);
}

float smooth(float x) {
    x = std::clamp(x, 0.f, 1.f);
    return x * x * (3.f - 2.f * x);
}

struct Rng {
    std::uint64_t s;
    float unit(unsigned i) const {
        return static_cast<float>(mix64(s ^ i) >> 40) / 16777216.f;
    }
    float range(unsigned i, float lo, float hi) const {
        return std::lerp(lo, hi, unit(i));
    }
    unsigned pick(unsigned i, unsigned n) const {
        return n ? static_cast<unsigned>(mix64(s ^ i) % n) : 0u;
    }
};

float valueNoise(std::uint64_t seed, std::uint64_t stream, float x, float z) {
    const int ix = static_cast<int>(std::floor(x));
    const int iz = static_cast<int>(std::floor(z));
    const float u = smooth(x - static_cast<float>(ix));
    const float v = smooth(z - static_cast<float>(iz));
    const auto at = [&](int sx, int sz) {
        return static_cast<float>(hash2(seed, stream, sx, sz) >> 40) / 8388608.f - 1.f;
    };
    return std::lerp(std::lerp(at(ix, iz), at(ix + 1, iz), u),
                     std::lerp(at(ix, iz + 1), at(ix + 1, iz + 1), u), v);
}

float distSqPointSegXZ(Vec3 p, Vec3 a, Vec3 b, float* outT = nullptr, float* outY = nullptr) {
    const float dx = b.x - a.x, dz = b.z - a.z;
    const float lenSq = dx * dx + dz * dz;
    const float t = lenSq > 1e-8f ? std::clamp(((p.x - a.x) * dx + (p.z - a.z) * dz) / lenSq, 0.f, 1.f) : 0.f;
    const float rx = p.x - (a.x + dx * t);
    const float rz = p.z - (a.z + dz * t);
    if (outT) *outT = t;
    if (outY) *outY = std::lerp(a.y, b.y, t);
    return rx * rx + rz * rz;
}

float distPointOBB(Vec3 p, Vec3 center, float yaw, Vec3 half) {
    const Vec3 d = p - center;
    const float c = std::cos(yaw), s = std::sin(yaw);
    // Rotate d into local space (-yaw)
    const float lx = d.x * c - d.z * s;
    const float lz = d.x * s + d.z * c;
    const float ox = std::max(0.f, std::abs(lx) - half.x);
    const float oz = std::max(0.f, std::abs(lz) - half.z);
    return std::hypot(ox, oz);
}

float signedDistOBB(Vec3 p, Vec3 center, float yaw, Vec3 half) {
    const Vec3 d = p - center;
    const float c = std::cos(yaw), s = std::sin(yaw);
    const float lx = d.x * c - d.z * s;
    const float lz = d.x * s + d.z * c;
    const float ox = std::abs(lx) - half.x;
    const float oz = std::abs(lz) - half.z;
    if (ox <= 0.f && oz <= 0.f) return std::max(ox, oz);
    return std::hypot(std::max(0.f, ox), std::max(0.f, oz));
}

float smin(float a, float b, float k) {
    if (k <= 0.f) return std::min(a, b);
    const float h = std::max(k - std::abs(a - b), 0.f) / k;
    return std::min(a, b) - h * h * k * 0.25f;
}

float evalEdgeY(const RoadEdge& edge, Vec3 a, Vec3 b, float t) {
    t = std::clamp(t, 0.f, 1.f);
    const float t1 = 1.f - t;
    return std::lerp(a.y, b.y, smooth(t)) + t * t1 * (t1 * edge.riseFrom - t * edge.riseTo);
}

float evalEdgeSlopeT(const RoadEdge& edge, Vec3 a, Vec3 b, float t) {
    t = std::clamp(t, 0.f, 1.f);
    const float t2 = t * t;
    return (6.f * t - 6.f * t2) * (b.y - a.y) +
           (1.f - 4.f * t + 3.f * t2) * edge.riseFrom -
           (2.f * t - 3.f * t2) * edge.riseTo;
}

Vec3 outwardUnitXZ(const MacroRegion& reg, unsigned nodeId, unsigned edgeIdx) {
    const auto& e = reg.edges[edgeIdx];
    const unsigned otherId = e.from == nodeId ? e.to : e.from;
    const Vec3 d{reg.nodes[otherId].p.x - reg.nodes[nodeId].p.x, 0.f,
                 reg.nodes[otherId].p.z - reg.nodes[nodeId].p.z};
    const float l = std::hypot(d.x, d.z);
    return l > 1e-5f ? Vec3{d.x / l, 0.f, d.z / l} : Vec3{1.f, 0.f, 0.f};
}

bool shouldTrimSidewalkAt(const MacroRegion& reg, unsigned nodeId, float myHalfWidth) {
    const auto& edges = reg.nodes[nodeId].edges;
    int nonDriveway = 0;
    float minNeighborWidth = 1e9f;
    for (unsigned ei : edges) {
        const auto& o = reg.edges[ei];
        if (o.kind == RoadClass::Driveway) continue;
        ++nonDriveway;
        if (!o.sidewalk) return true;
        minNeighborWidth = std::min(minNeighborWidth, o.halfWidth);
    }
    if (nonDriveway <= 1) return true;
    return nonDriveway >= 3 && myHalfWidth > minNeighborWidth + 0.05f;
}

float pavementDistance(const MacroRegion&,const RoadEdge&,Vec3,float);
float sidewalkEdgeDist(const MacroRegion& reg, const RoadEdge& e, Vec3 p) {
    if (!e.sidewalk) return 100.f;
    const Vec3 a = reg.nodes[e.from].p, b = reg.nodes[e.to].p;
    const float dx = b.x - a.x, dz = b.z - a.z;
    const float len = std::hypot(dx, dz);
    if (len < 1e-4f) return 100.f;
    const float ux = dx / len, uz = dz / len;
    const float s = (p.x - a.x) * ux + (p.z - a.z) * uz;
    const float d = std::sqrt(distSqPointSegXZ(p, a, b));
    float dSw = pavementDistance(reg,e,p,d) - 1.85f;
    if (shouldTrimSidewalkAt(reg, e.from, e.halfWidth)) dSw = std::max(dSw, -s);
    if (shouldTrimSidewalkAt(reg, e.to, e.halfWidth)) dSw = std::max(dSw, s - len);
    return dSw;
}

struct SurfaceValues {
    float asphalt = 100.f;
    float gravel = 100.f;
    float sidewalk = 100.f;
};

void accumulateJunctionFillets(const MacroRegion& reg, unsigned nodeId, Vec3 p, SurfaceValues& sv) {
    const auto& node = reg.nodes[nodeId];
    if (node.edges.size() < 2) return;
    const float dx = p.x - node.p.x, dz = p.z - node.p.z;
    const float distNode = std::hypot(dx, dz);
    if (distNode > 12.f) return;

    for (size_t i = 0; i < node.edges.size(); ++i) {
        const unsigned ei = node.edges[i];
        const auto& eA = reg.edges[ei];
        const Vec3 uA = outwardUnitXZ(reg, nodeId, ei);
        const float dSegA = std::sqrt(distSqPointSegXZ(p, reg.nodes[eA.from].p, reg.nodes[eA.to].p));
        const float dRoadA = dSegA - eA.halfWidth;
        const float dSwA = eA.sidewalk ? sidewalkEdgeDist(reg, eA, p) : 100.f;

        for (size_t j = i + 1; j < node.edges.size(); ++j) {
            const unsigned ej = node.edges[j];
            const auto& eB = reg.edges[ej];
            const float maxReach = std::max(eA.halfWidth, eB.halfWidth) + 7.5f;
            if (distNode > maxReach) continue;

            const Vec3 uB = outwardUnitXZ(reg, nodeId, ej);
            const float dotUV = uA.x * uB.x + uA.z * uB.z;
            const bool gravelToAsphalt =
                (eA.kind == RoadClass::CountryGravel && eB.kind != RoadClass::CountryGravel && eB.kind != RoadClass::Driveway) ||
                (eB.kind == RoadClass::CountryGravel && eA.kind != RoadClass::CountryGravel && eA.kind != RoadClass::Driveway);
            const float minDot = gravelToAsphalt ? -0.96f : -0.85f;
            if (dotUV <= minDot) continue;

            const Vec3 bis = unit(Vec3{uA.x + uB.x, 0.f, uA.z + uB.z});
            const float sec = dx * bis.x + dz * bis.z;
            if (sec <= 0.f) continue;

            const float angW = smooth((dotUV - minDot) / std::max(0.2f, -minDot));
            const float secW = smooth(sec / 1.4f);
            const float dSegB = std::sqrt(distSqPointSegXZ(p, reg.nodes[eB.from].p, reg.nodes[eB.to].p));
            const float dRoadB = dSegB - eB.halfWidth;

            if (eA.kind != RoadClass::CountryGravel && eB.kind != RoadClass::CountryGravel) {
                const float kMax = (eA.kind == RoadClass::Driveway || eB.kind == RoadClass::Driveway) ? 1.1f : 2.2f;
                sv.asphalt = std::min(sv.asphalt, smin(dRoadA, dRoadB, kMax * angW * secW));
            } else if (gravelToAsphalt) {
                sv.gravel = std::min(sv.gravel, smin(dRoadA, dRoadB, 2.2f * angW * secW));
            }
            if (eA.sidewalk && eB.sidewalk) {
                const float dSwB = sidewalkEdgeDist(reg, eB, p);
                sv.sidewalk = std::min(sv.sidewalk, smin(dSwA, dSwB, 2.2f * angW * secW));
            }
        }
    }
}

// Share the turning head footprint across grading, wheel queries and meshes.
float pavementDistance(const MacroRegion& reg,const RoadEdge& e,Vec3 p,float distance){
    float d=distance-e.halfWidth;
    for(unsigned id:{e.from,e.to}){
        const auto& n=reg.nodes[id];
        if(n.courtRadius>0.f)d=std::min(d,std::hypot(p.x-n.p.x,p.z-n.p.z)-n.courtRadius);
    }
    return d;
}

SurfaceValues evalSurfacesAtPoint(const MacroRegion& reg, unsigned bIdx, Vec3 p) {
    SurfaceValues sv;
    std::array<unsigned, 64> seenNodes{};
    unsigned seenCount = 0;

    for (unsigned ei : reg.edgeBuckets[bIdx]) {
        const auto& e = reg.edges[ei];
        const float d = std::sqrt(distSqPointSegXZ(p, reg.nodes[e.from].p, reg.nodes[e.to].p));
        const float dRoad = pavementDistance(reg,e,p,d);
        if (e.kind == RoadClass::CountryGravel) sv.gravel = std::min(sv.gravel, dRoad);
        else sv.asphalt = std::min(sv.asphalt, dRoad);
        if (e.sidewalk) sv.sidewalk = std::min(sv.sidewalk, sidewalkEdgeDist(reg, e, p));

        for (unsigned nid : {e.from, e.to}) {
            if (reg.nodes[nid].edges.size() < 2) continue;
            if (std::hypot(p.x - reg.nodes[nid].p.x, p.z - reg.nodes[nid].p.z) > 12.f) continue;
            bool dup = false;
            for (unsigned k = 0; k < seenCount; ++k) {
                if (seenNodes[k] == nid) { dup = true; break; }
            }
            if (!dup && seenCount < seenNodes.size()) {
                seenNodes[seenCount++] = nid;
                accumulateJunctionFillets(reg, nid, p, sv);
            }
        }
    }

    for (unsigned li : reg.lotBuckets[bIdx]) {
        const auto& l = reg.lots[li];
        if (!l.isPark) continue;
        if (signedDistOBB(p, l.center, l.yaw, l.half) <= 0.f) {
            const float pathD = std::min(std::abs(p.x - l.center.x) - 1.15f, std::abs(p.z - l.center.z) - 1.15f);
            sv.sidewalk = std::min(sv.sidewalk, pathD);
        }
    }
    return sv;
}

void computeRoadHermite(MacroRegion& reg) {
    for (auto& edge : reg.edges) {
        const Vec3 a = reg.nodes[edge.from].p, b = reg.nodes[edge.to].p;
        edge.length = std::max(.01f, std::hypot(b.x - a.x, b.z - a.z));
        edge.flareFrom = 0.f;
        edge.flareTo = 0.f;
        if (edge.kind == RoadClass::Driveway) {
            edge.riseFrom = 0.f;
            edge.riseTo = 0.f;
            continue;
        }
        const float run = edge.length;

        auto nodeRise = [&](unsigned id, unsigned otherEnd) -> float {
            const auto& node = reg.nodes[id];
            std::vector<unsigned> roadEdges;
            roadEdges.reserve(node.edges.size());
            for (unsigned ei : node.edges) {
                if (reg.edges[ei].kind != RoadClass::Driveway) roadEdges.push_back(ei);
            }
            const float sEdge = (reg.nodes[otherEnd].p.y - node.p.y) / run;
            const float maxNodeGrade = (edge.kind == RoadClass::Arterial || edge.kind == RoadClass::UrbanStreet) ? 0.088f : 0.105f;
            if (roadEdges.size() < 2) {
                return run * std::clamp(0.5f * sEdge, -maxNodeGrade, maxNodeGrade);
            }

            const Vec3 uEdge = outwardUnitXZ(reg, id, static_cast<unsigned>(&edge - reg.edges.data()));

            if (roadEdges.size() == 2) {
                const unsigned thisIdx = static_cast<unsigned>(&edge - reg.edges.data());
                const unsigned otherIdx = roadEdges[0] == thisIdx ? roadEdges[1] : roadEdges[0];
                const auto& nb = reg.edges[otherIdx];
                const unsigned nbOther = nb.from == id ? nb.to : nb.from;
                const Vec3 uNb = outwardUnitXZ(reg, id, otherIdx);
                const float dotCont = -(uEdge.x * uNb.x + uEdge.z * uNb.z);
                if (dotCont <= 0.65f) return 0.f;
                const float lenNb = std::max(.01f, std::hypot(reg.nodes[nbOther].p.x - node.p.x,
                                                               reg.nodes[nbOther].p.z - node.p.z));
                const float sPrev = (node.p.y - reg.nodes[nbOther].p.y) / lenNb;
                if (sPrev * sEdge <= 0.f) return 0.f;
                const float harm = 2.f * sPrev * sEdge / (sPrev + sEdge);
                return run * std::clamp(harm, -maxNodeGrade, maxNodeGrade);
            }

            // Degree >= 3 non-driveway intersection: fit a consistent grade-limited local junction plane
            double a00 = 0.0, a01 = 0.0, a11 = 0.0, b0 = 0.0, b1 = 0.0;
            for (unsigned ei : roadEdges) {
                const auto& re = reg.edges[ei];
                const unsigned oId = re.from == id ? re.to : re.from;
                const float rLen = std::max(.01f, std::hypot(reg.nodes[oId].p.x - node.p.x,
                                                             reg.nodes[oId].p.z - node.p.z));
                const Vec3 u = outwardUnitXZ(reg, id, ei);
                const float s = (reg.nodes[oId].p.y - node.p.y) / rLen;
                const double w = static_cast<double>(std::clamp(rLen / 12.f, 0.25f, 1.f));
                a00 += w * u.x * u.x;
                a01 += w * u.x * u.z;
                a11 += w * u.z * u.z;
                b0 += w * u.x * s;
                b1 += w * u.z * s;
            }
            const double det = a00 * a11 - a01 * a01;
            if (det <= 1e-4) {
                // Near-collinear multi-edge fallback: find best collinear partner
                float bestDot = 0.65f;
                unsigned bestIdx = unsigned(-1);
                for (unsigned ei : roadEdges) {
                    if (reg.edges.data() + ei == &edge) continue;
                    const Vec3 uNb = outwardUnitXZ(reg, id, ei);
                    const float dc = -(uEdge.x * uNb.x + uEdge.z * uNb.z);
                    if (dc > bestDot) { bestDot = dc; bestIdx = ei; }
                }
                if (bestIdx == unsigned(-1)) return 0.f;
                const auto& nb = reg.edges[bestIdx];
                const unsigned nbOther = nb.from == id ? nb.to : nb.from;
                const float lenNb = std::max(.01f, std::hypot(reg.nodes[nbOther].p.x - node.p.x,
                                                               reg.nodes[nbOther].p.z - node.p.z));
                const float sPrev = (node.p.y - reg.nodes[nbOther].p.y) / lenNb;
                if (sPrev * sEdge <= 0.f) return 0.f;
                const float harm = 2.f * sPrev * sEdge / (sPrev + sEdge);
                return run * std::clamp(harm, -maxNodeGrade, maxNodeGrade);
            }
            float gx = static_cast<float>((a11 * b0 - a01 * b1) / det);
            float gz = static_cast<float>((a00 * b1 - a01 * b0) / det);
            const float gMag = std::hypot(gx, gz);
            if (gMag > 0.085f) {
                const float scale = 0.085f / gMag;
                gx *= scale;
                gz *= scale;
            }
            const float sPlane = gx * uEdge.x + gz * uEdge.z;
            if (sPlane * sEdge <= 0.f) return 0.f;
            const float sClamped = sEdge > 0.f ? std::min(sPlane, 1.45f * sEdge) : std::max(sPlane, 1.45f * sEdge);
            return run * std::clamp(sClamped, -maxNodeGrade, maxNodeGrade);
        };

        edge.riseFrom = nodeRise(edge.from, edge.to);
        edge.riseTo = -nodeRise(edge.to, edge.from);
    }
}

void rebuildEdgeBuckets(MacroRegion& reg) {
    for (auto& b : reg.edgeBuckets) b.clear();
    const int xOff = reg.rx * regionChunks + regionOriginChunkOffset;
    const int zOff = reg.rz * regionChunks + regionOriginChunkOffset;
    for (unsigned ei = 0; ei < reg.edges.size(); ++ei) {
        const auto& e = reg.edges[ei];
        const Vec3 a = reg.nodes[e.from].p, b = reg.nodes[e.to].p;
        const float pad = e.halfWidth + 16.f;
        const int x0 = std::clamp(chunkAt({std::min(a.x, b.x) - pad, 0, 0}).x - xOff, 0, regionChunks - 1);
        const int x1 = std::clamp(chunkAt({std::max(a.x, b.x) + pad, 0, 0}).x - xOff, 0, regionChunks - 1);
        const int z0 = std::clamp(chunkAt({0, 0, std::min(a.z, b.z) - pad}).z - zOff, 0, regionChunks - 1);
        const int z1 = std::clamp(chunkAt({0, 0, std::max(a.z, b.z) + pad}).z - zOff, 0, regionChunks - 1);
        for (int lz = z0; lz <= z1; ++lz)
            for (int lx = x0; lx <= x1; ++lx)
                reg.edgeBuckets[lz * regionChunks + lx].push_back(ei);
    }
}

float sampleRoadGrade(std::uint32_t seed, const MacroRegion& reg, unsigned bIdx,
                      float x, float z, float* outNonDrivewayInfluence = nullptr) {
    float base = elevationField(seed, x, z);
    float ridgeWeight = 0.f;
    if (reg.rx == 0 && reg.rz == 0 && x >= 116.f && x <= 211.f) {
        const bool upper = z >= 133.f;
        const float localZ = z - (upper ? 96.f : 0.f);
        if (localZ >= 37.f && localZ <= 118.f) {
            base = preservedRidgeHeight(seed, x, z, upper, base);
            const float inside = std::min({x - 116.f, 211.f - x, localZ - 37.f, 118.f - localZ});
            ridgeWeight = smooth(inside / 5.f);
        }
    }
    float influence = 0.f, totalWeight = 0.f, weightedY = 0.f;
    float nonDrivewayInfluence = 0.f;
    for (unsigned ei : reg.edgeBuckets[bIdx]) {
        const auto& edge = reg.edges[ei];
        const auto a = reg.nodes[edge.from].p, b = reg.nodes[edge.to].p;
        float t;
        const float d = std::sqrt(distSqPointSegXZ({x, 0, z}, a, b, &t));
        const float y = evalEdgeY(edge, a, b, t);
        const float cutFill = std::abs(y - base);
        const float shoulderWidth = std::clamp(5.5f + cutFill * 1.1f, 5.5f, 11.0f);
        const float plateau = (edge.kind == RoadClass::Driveway) ? 1.0f : 1.45f;
        const float outer = pavementDistance(reg,edge,{x,0,z},d);
        const float shoulder = 1.f - smooth((outer - plateau) / shoulderWidth);
        if (shoulder <= 0.f) continue;
        const float weight = shoulder * shoulder / (1.f + d * d);
        weightedY += weight * y;
        totalWeight += weight;
        influence = std::max(influence, shoulder);
        if (edge.kind != RoadClass::Driveway && outer <= 1.4f) {
            nonDrivewayInfluence = std::max(nonDrivewayInfluence, 1.f - smooth(outer / 1.4f));
        }
    }
    if (outNonDrivewayInfluence) *outNonDrivewayInfluence = nonDrivewayInfluence;
    return totalWeight > 0.f ? std::lerp(base, weightedY / totalWeight, influence * (1.f - ridgeWeight)) : base;
}

bool segIntersect2D(Vec3 a, Vec3 b, Vec3 c, Vec3 d, float& ta, float& tb, Vec3& hit) {
    const float rX = b.x - a.x, rZ = b.z - a.z;
    const float sX = d.x - c.x, sZ = d.z - c.z;
    const float denom = rX * sZ - rZ * sX;
    if (std::abs(denom) < 1e-5f) return false;
    const float qpx = c.x - a.x, qpz = c.z - a.z;
    ta = (qpx * sZ - qpz * sX) / denom;
    tb = (qpx * rZ - qpz * rX) / denom;
    if (ta < -.00001f || ta > 1.00001f || tb < -.00001f || tb > 1.00001f) return false;
    hit = {a.x + rX * ta, 0.5f * (std::lerp(a.y, b.y, ta) + std::lerp(c.y, d.y, tb)), a.z + rZ * ta};
    return true;
}

bool inPreservedRegion00Anchor(float x, float z) {
    // Starter yard (0,0), North Relay (0,4), and Lower/Upper Ridge corridor
    if (x >= -10.f && x <= 40.f && z >= -10.f && z <= 40.f) return true;
    if (x >= -6.f && x <= 38.f && z >= 122.f && z <= 166.f) return true;
    if (x >= 114.f && x <= 214.f && z >= 34.f && z <= 220.f) return true;
    return false;
}

struct PortSpec {
    Vec3 pos;
    Vec3 inwardDir; // points into the region that owns this stub
    float halfWidth;
    RoadClass kind;
};

// Edge-local deterministic boundary ports shared between adjacent 512m regions.
std::vector<PortSpec> edgePorts(std::uint32_t seed, int rx, int rz, bool northEdge) {
    std::vector<PortSpec> out;
    const float ox = static_cast<float>(rx * regionChunks + regionOriginChunkOffset) * chunkSize;
    const float oz = static_cast<float>(rz * regionChunks + regionOriginChunkOffset) * chunkSize;
    if (northEdge) {
        const float bz = oz + regionSize;
        if (rx == 0 && (rz == -1 || rz == 0)) {
            out.push_back({{25.5f, elevationField(seed, 25.5f, bz), bz}, {0, 0, 1}, 3.15f, RoadClass::Arterial});
            out.push_back({{121.5f, elevationField(seed, 121.5f, bz), bz}, {0, 0, 1}, 3.15f, RoadClass::Arterial});
            if (rz == 0) {
                const Rng rng{hash2(seed, netPortStream, rx, rz * 2 + 1)};
                const float px = rng.range(0, 240.f, 336.f);
                out.push_back({{px, elevationField(seed, px, bz), bz}, {0, 0, 1}, 2.45f, RoadClass::CountryGravel});
            }
            return out;
        }
        const Rng rng{hash2(seed, netPortStream, rx, rz * 2 + 1)};
        const float px1 = ox + rng.range(1, 96.f, 210.f);
        const float px2 = ox + rng.range(2, 300.f, 416.f);
        out.push_back({{px1, elevationField(seed, px1, bz), bz}, {0, 0, 1}, 3.15f, RoadClass::Arterial});
        out.push_back({{px2, elevationField(seed, px2, bz), bz}, {0, 0, 1}, 2.45f, RoadClass::CountryGravel});
    } else {
        const float bx = ox + regionSize;
        if (rz == 0 && (rx == -1 || rx == 0)) {
            out.push_back({{bx, elevationField(seed, bx, 25.5f), 25.5f}, {1, 0, 0}, 3.15f, RoadClass::Arterial});
            const Rng rng{hash2(seed, netPortStream ^ 17ULL, rx, rz)};
            const float pz = rng.range(0, 96.f, 168.f);
            out.push_back({{bx, elevationField(seed, bx, pz), pz}, {1, 0, 0},
                           rx == -1 ? 3.15f : 2.55f, rx == -1 ? RoadClass::Arterial : RoadClass::CountryGravel});
            return out;
        }
        const Rng rng{hash2(seed, netPortStream ^ 17ULL, rx, rz)};
        const float pz1 = oz + rng.range(1, 96.f, 210.f);
        const float pz2 = oz + rng.range(2, 300.f, 416.f);
        out.push_back({{bx, elevationField(seed, bx, pz1), pz1}, {1, 0, 0}, 3.15f, RoadClass::Arterial});
        out.push_back({{bx, elevationField(seed, bx, pz2), pz2}, {1, 0, 0}, 2.45f, RoadClass::CountryGravel});
    }
    return out;
}

std::string settlementName(std::uint64_t s, SettlementType type) {
    static constexpr const char* prefixes[]{
        "Oak", "Alder", "Pine", "Briar", "Cedar", "Ash", "Mill", "Stone",
        "Copper", "River", "ridge", "Glen", "Amber", "Lark", "Moss", "Iron"
    };
    static constexpr const char* citySuffixes[]{"port", "haven", "cross", "field", "hurst", "gate"};
    static constexpr const char* townSuffixes[]{"ton", "ford", "brook", "stead", "wick", "bury"};
    static constexpr const char* villageSuffixes[]{"crest", "hollow", "slope", "ridge", "vale", "bank"};
    static constexpr const char* indSuffixes[]{" Yard", " Works", " Depot", " Sidings"};
    static constexpr const char* farmSuffixes[]{" Farm", " Crossing", " Pastures", " Grange"};
    const Rng rng{s};
    std::string p = prefixes[rng.pick(1, 16)];
    if (p[0] >= 'a' && p[0] <= 'z') p[0] = static_cast<char>(p[0] - 'a' + 'A');
    switch (type) {
    case SettlementType::Starter: return "Starter Yard";
    case SettlementType::CityDistrict: return p + citySuffixes[rng.pick(2, 6)];
    case SettlementType::Town: return p + townSuffixes[rng.pick(2, 6)];
    case SettlementType::HillsideVillage: return p + villageSuffixes[rng.pick(2, 6)];
    case SettlementType::Industrial: return p + indSuffixes[rng.pick(2, 4)];
    case SettlementType::Hamlet: return p + " Hamlet";
    case SettlementType::FarmRoadside: return p + farmSuffixes[rng.pick(2, 4)];
    }
    return p;
}

struct GraphBuilder {
    MacroRegion& reg;
    std::uint32_t seed;

    unsigned addNode(Vec3 p, bool pinned = false, float snap = 0.08f) {
        for (unsigned i = 0; i < reg.nodes.size(); ++i) {
            if (std::hypot(reg.nodes[i].p.x - p.x, reg.nodes[i].p.z - p.z) < snap) {
                if (pinned) { reg.nodes[i].p = p; reg.nodes[i].pinned = true; }
                return i;
            }
        }
        reg.nodes.push_back({p, pinned, {}});
        return static_cast<unsigned>(reg.nodes.size() - 1);
    }

    void addEdge(unsigned a, unsigned b, float halfWidth, RoadClass kind, bool sidewalk = false) {
        if (a == b) return;
        for (const auto& e : reg.edges) {
            if ((e.from == a && e.to == b) || (e.from == b && e.to == a)) return;
        }
        reg.edges.push_back({a, b, halfWidth, kind, sidewalk});
    }

    void addPolyline(const std::vector<Vec3>& pts, float halfWidth, RoadClass kind, bool sidewalk, bool pinEnds = false) {
        if (pts.size() < 2) return;
        std::vector<unsigned> ids;
        ids.reserve(pts.size());
        for (size_t i = 0; i < pts.size(); ++i) {
            const bool pin = pinEnds && (i == 0 || i + 1 == pts.size());
            ids.push_back(addNode(pts[i], pin, 0.25f));
        }
        for (size_t i = 1; i < ids.size(); ++i) addEdge(ids[i - 1], ids[i], halfWidth, kind, sidewalk);
    }

    // Coarse 33x33 terrain-cost A* over [origin+24, origin+488]
    std::vector<Vec3> routeTerrain(Vec3 start, Vec3 goal, std::array<bool, 33 * 33>& usedCells,
                                   const std::array<float, 33 * 33>& existingRoadDist,
                                   bool avoidPreserved, float maxStepCost = 1.f) {
        constexpr int G = 33;
        constexpr float step = 14.5f;
        const float ox = reg.origin.x + 24.f, oz = reg.origin.z + 24.f;
        auto toCell = [&](Vec3 p) -> std::pair<int, int> {
            return {std::clamp(static_cast<int>(std::lround((p.x - ox) / step)), 0, G - 1),
                    std::clamp(static_cast<int>(std::lround((p.z - oz) / step)), 0, G - 1)};
        };
        auto toWorld = [&](int gx, int gz) -> Vec3 {
            const float x = ox + gx * step, z = oz + gz * step;
            return {x, elevationField(seed, x, z), z};
        };
        const auto [sx, sz] = toCell(start);
        const auto [gx, gz] = toCell(goal);
        const int sIdx = sz * G + sx, gIdx = gz * G + gx;

        auto runAStar = [&](bool hardPreserved) {
            std::vector<float> gCost(G * G, 1e9f);
            std::vector<int> parent(G * G, -1);
            using Item = std::pair<float, int>;
            std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pq;
            gCost[sIdx] = 0.f;
            pq.push({0.f, sIdx});
            constexpr int dx8[8]{1, -1, 0, 0, 1, 1, -1, -1};
            constexpr int dz8[8]{0, 0, 1, -1, 1, -1, 1, -1};
            while (!pq.empty()) {
                const auto [f, cur] = pq.top();
                pq.pop();
                if (cur == gIdx) break;
                const int cx = cur % G, cz = cur / G;
                const Vec3 pc = toWorld(cx, cz);
                if (f > gCost[cur] + std::hypot(float(gx - cx), float(gz - cz)) * step + 1e-3f) continue;
                for (int k = 0; k < 8; ++k) {
                    const int nx = cx + dx8[k], nz = cz + dz8[k];
                    if (nx < 0 || nx >= G || nz < 0 || nz >= G) continue;
                    const int nIdx = nz * G + nx;
                    const Vec3 pn = toWorld(nx, nz);
                    const float dStart = std::hypot(pn.x - start.x, pn.z - start.z);
                    const float dGoal = std::hypot(pn.x - goal.x, pn.z - goal.z);
                    float preservedPenalty = 0.f;
                    if (avoidPreserved && reg.rx == 0 && reg.rz == 0 && dStart > 26.f && dGoal > 26.f) {
                        const bool nearSpineX = std::hypot(pn.x - 121.5f, pn.z - 121.5f) < 28.f;
                        if (inPreservedRegion00Anchor(pn.x, pn.z) || nearSpineX) {
                            if (hardPreserved) continue;
                            preservedPenalty = 400.f;
                        }
                    }
                    const float d = std::hypot(pn.x - pc.x, pn.z - pc.z);
                    const float slope = (pn.y - pc.y) / std::max(1.f, d);
                    float cost = d * (1.f + 16.f * slope * slope) * maxStepCost + preservedPenalty;
                    if (dStart > 24.f && dGoal > 24.f) {
                        if (usedCells[nIdx]) cost *= 0.58f;
                        else if (existingRoadDist[nIdx] < 14.f) cost *= 2.8f;
                        else if (existingRoadDist[nIdx] < 20.f) cost *= 1.65f;
                    }
                    if (parent[cur] >= 0) {
                        const int px = parent[cur] % G, pz = parent[cur] / G;
                        const float prevDx = static_cast<float>(cx - px), prevDz = static_cast<float>(cz - pz);
                        const float curDx = static_cast<float>(nx - cx), curDz = static_cast<float>(nz - cz);
                        const float dotDir = (prevDx * curDx + prevDz * curDz) /
                                             (std::hypot(prevDx, prevDz) * std::hypot(curDx, curDz));
                        cost += (1.f - dotDir) * 3.5f;
                    }
                    const float ng = gCost[cur] + cost;
                    if (ng < gCost[nIdx]) {
                        gCost[nIdx] = ng;
                        parent[nIdx] = cur;
                        const float h = std::hypot(static_cast<float>(gx - nx), static_cast<float>(gz - nz)) * step * 0.6f;
                        pq.push({ng + h, nIdx});
                    }
                }
            }
            return parent;
        };

        auto parent = runAStar(true);
        if (parent[gIdx] < 0 && sIdx != gIdx && avoidPreserved) {
            parent = runAStar(false);
        }

        std::vector<Vec3> raw;
        if (parent[gIdx] < 0 && sIdx != gIdx) {
            raw = {start, goal};
        } else {
            for (int c = gIdx; c >= 0; c = parent[c]) {
                usedCells[c] = true;
                raw.push_back(toWorld(c % G, c / G));
                if (c == sIdx) break;
            }
            std::reverse(raw.begin(), raw.end());
            raw.front() = start;
            raw.back() = goal;
        }
        if(raw.size()<2)return {start,goal};
        if (raw.size() == 2) return raw;
        // Two Chaikin corner-smoothing passes preserving exact start & goal for smooth driving curves
        auto chaikinPass = [](const std::vector<Vec3>& pts) {
            if (pts.size() <= 2) return pts;
            std::vector<Vec3> out;
            out.reserve(pts.size() * 2);
            out.push_back(pts.front());
            for (size_t i = 0; i + 1 < pts.size(); ++i) {
                const Vec3 a = pts[i], b = pts[i + 1];
                if (i > 0) out.push_back(a * 0.75f + b * 0.25f);
                if (i + 2 < pts.size()) out.push_back(a * 0.25f + b * 0.75f);
            }
            out.push_back(pts.back());
            return out;
        };
        const std::vector<Vec3> smoothPts = chaikinPass(chaikinPass(raw));
        // Prune points closer than 7.5 m to previous
        std::vector<Vec3> clean{smoothPts.front()};
        for (size_t i = 1; i + 1 < smoothPts.size(); ++i) {
            if (std::hypot(smoothPts[i].x - clean.back().x, smoothPts[i].z - clean.back().z) >= 7.5f) {
                auto p = smoothPts[i];
                p.y = elevationField(seed, p.x, p.z);
                clean.push_back(p);
            }
        }
        clean.push_back(smoothPts.back());
        return clean;
    }

    void rationalize() {
        auto snapNodes = [&](float maxDist) {
            std::vector<unsigned> parent(reg.nodes.size());
            for (unsigned i = 0; i < parent.size(); ++i) parent[i] = i;
            auto find = [&](unsigned x) {
                while (parent[x] != x) x = parent[x] = parent[parent[x]];
                return x;
            };
            for (unsigned i = 0; i < reg.nodes.size(); ++i) {
                for (unsigned j = i + 1; j < reg.nodes.size(); ++j) {
                    const unsigned ri = find(i), rj = find(j);
                    if (ri == rj) continue;
                    const float d = std::hypot(reg.nodes[ri].p.x - reg.nodes[rj].p.x,
                                               reg.nodes[ri].p.z - reg.nodes[rj].p.z);
                    if (d > maxDist) continue;
                    if (reg.nodes[ri].pinned && reg.nodes[rj].pinned && d > 0.05f) continue;
                    const unsigned keep = (reg.nodes[rj].pinned && !reg.nodes[ri].pinned) ? rj : ri;
                    const unsigned drop = (keep == ri) ? rj : ri;
                    parent[drop] = keep;
                }
            }
            for (auto& e : reg.edges) {
                e.from = find(e.from);
                e.to = find(e.to);
            }
        };

        // 1. Snap nearby nodes (up to 3.6m for unpinned nodes; pinned nodes dominate)
        snapNodes(3.6f);

        // 1b. T-junction snapping: snap unpinned endpoints onto nearby non-adjacent edges
        std::vector<std::vector<unsigned>> adjNodes(reg.nodes.size());
        for (const auto& e : reg.edges) {
            if (e.from == e.to) continue;
            adjNodes[e.from].push_back(e.to);
            adjNodes[e.to].push_back(e.from);
        }
        for (unsigned ni = 0; ni < reg.nodes.size(); ++ni) {
            if (reg.nodes[ni].pinned || adjNodes[ni].empty()) continue;
            float bestD = 1e9f;
            Vec3 bestPos = reg.nodes[ni].p;
            bool found = false;
            for (const auto& ej : reg.edges) {
                if (ej.kind == RoadClass::Driveway || ej.from == ej.to) continue;
                if (ej.from == ni || ej.to == ni) continue;
                const bool sharesNeighbor = std::any_of(adjNodes[ni].begin(), adjNodes[ni].end(), [&](unsigned nb) {
                    return nb == ej.from || nb == ej.to;
                });
                if (sharesNeighbor) continue;
                const Vec3 a = reg.nodes[ej.from].p, b = reg.nodes[ej.to].p;
                float t = 0.f, ry = 0.f;
                const float d = std::sqrt(distSqPointSegXZ(reg.nodes[ni].p, a, b, &t, &ry));
                if (d < ej.halfWidth + 1.4f && d < bestD) {
                    bestD = d;
                    bestPos = {std::lerp(a.x, b.x, t), ry, std::lerp(a.z, b.z, t)};
                    found = true;
                }
            }
            if (found) reg.nodes[ni].p = bestPos;
        }
        snapNodes(1.8f);

        // Collect crossings against the unchanged input, including a street ending on
        // the interior of another. Split each edge once in parameter order.
        std::vector<std::vector<std::pair<float,unsigned>>> cuts(reg.edges.size());
        for(size_t i=0;i<reg.edges.size();++i){
            const auto a=reg.edges[i];
            if (a.from == a.to) continue;
            for(size_t j=i+1;j<reg.edges.size();++j){
                const auto b=reg.edges[j];
                if (b.from == b.to) continue;
                const auto a0=reg.nodes[a.from].p, a1=reg.nodes[a.to].p;
                const auto b0=reg.nodes[b.from].p, b1=reg.nodes[b.to].p;
                auto splitAtEndpoint=[&](size_t index,const RoadEdge& edge,Vec3 start,Vec3 end,unsigned node) {
                    if(node==edge.from || node==edge.to)return;
                    float t;
                    if(distSqPointSegXZ(reg.nodes[node].p,start,end,&t)<.0025f && t>0.f && t<1.f)
                        cuts[index].emplace_back(t,node);
                };
                // A shared subsegment has no unique line intersection. Cutting
                // at both endpoints allows normal edge deduplication to merge it.
                splitAtEndpoint(i,a,a0,a1,b.from);
                splitAtEndpoint(i,a,a0,a1,b.to);
                splitAtEndpoint(j,b,b0,b1,a.from);
                splitAtEndpoint(j,b,b0,b1,a.to);
                if(a.from==b.from||a.from==b.to||a.to==b.from||a.to==b.to)continue;
                float u,v; Vec3 intersection;
                if(!segIntersect2D(a0,a1,b0,b1,u,v,intersection))continue;
                const auto n=addNode(intersection,false,.08f);
                if(n!=a.from&&n!=a.to)cuts[i].emplace_back(u,n);
                if(n!=b.from&&n!=b.to)cuts[j].emplace_back(v,n);
            }
        }
        for(size_t i=0;i<cuts.size();++i){
            const auto edge=reg.edges[i];
            if (edge.from == edge.to) continue;
            unsigned from=edge.from;
            std::sort(cuts[i].begin(),cuts[i].end());
            for(auto [t,node]:cuts[i]){
                if(from!=node)reg.edges.push_back({from,node,edge.halfWidth,edge.kind,edge.sidewalk});
                from=node;
            }
            reg.edges[i].from=from;
        }
        auto dedupAndRebuild = [&]() {
            std::vector<RoadEdge> clean;
            clean.reserve(reg.edges.size());
            for (const auto& e : reg.edges) {
                if (e.from == e.to) continue;
                const float len = std::hypot(reg.nodes[e.to].p.x - reg.nodes[e.from].p.x,
                                             reg.nodes[e.to].p.z - reg.nodes[e.from].p.z);
                if (len < 0.01f) continue;
                auto it = std::find_if(clean.begin(), clean.end(), [&](const RoadEdge& o) {
                    return (o.from == e.from && o.to == e.to) || (o.from == e.to && o.to == e.from);
                });
                if (it == clean.end()) clean.push_back(e);
                else {
                    it->halfWidth = std::max(it->halfWidth, e.halfWidth);
                    it->sidewalk |= e.sidewalk;
                    if (static_cast<unsigned>(e.kind) < static_cast<unsigned>(it->kind)) it->kind = e.kind;
                }
            }
            reg.edges = std::move(clean);
            for (auto& node : reg.nodes) node.edges.clear();
            for (unsigned i = 0; i < reg.edges.size(); ++i) {
                reg.nodes[reg.edges[i].from].edges.push_back(i);
                reg.nodes[reg.edges[i].to].edges.push_back(i);
            }
        };
        // 4. Deduplicate & drop zero-length edges, then collapse < 2.5m unpinned slivers
        dedupAndRebuild();
        for (int pass = 0; pass < 32; ++pass) {
            int collapseIdx = -1;
            float bestLen = 2.5f;
            for (unsigned i = 0; i < reg.edges.size(); ++i) {
                const auto& e = reg.edges[i];
                if (reg.nodes[e.from].pinned || reg.nodes[e.to].pinned) continue;
                const float len = std::hypot(reg.nodes[e.to].p.x - reg.nodes[e.from].p.x,
                                             reg.nodes[e.to].p.z - reg.nodes[e.from].p.z);
                if (len < bestLen) {
                    bestLen = len;
                    collapseIdx = static_cast<int>(i);
                }
            }
            if (collapseIdx < 0) break;
            const auto ce = reg.edges[collapseIdx];
            const size_t degA = reg.nodes[ce.from].edges.size();
            const size_t degB = reg.nodes[ce.to].edges.size();
            const unsigned keep = (degB > degA) ? ce.to : ce.from;
            const unsigned drop = (keep == ce.from) ? ce.to : ce.from;
            if (degA == degB || (degA <= 2 && degB <= 2)) {
                reg.nodes[keep].p = (reg.nodes[keep].p + reg.nodes[drop].p) * 0.5f;
            }
            for (auto& e : reg.edges) {
                if (e.from == drop) e.from = keep;
                if (e.to == drop) e.to = keep;
            }
            dedupAndRebuild();
        }
        // 5. Elevation relaxation + grade clamping for smooth drivable slopes
        for (int iter = 0; iter < 14; ++iter) {
            for (unsigned ni = 0; ni < reg.nodes.size(); ++ni) {
                auto& node = reg.nodes[ni];
                if (node.pinned || node.edges.empty()) continue;
                float sumY = elevationField(seed, node.p.x, node.p.z) * 0.25f;
                float sumW = 0.25f;
                for (unsigned ei : node.edges) {
                    const auto& e = reg.edges[ei];
                    const unsigned other = e.from == ni ? e.to : e.from;
                    const float len = std::max(1.f, std::hypot(reg.nodes[other].p.x - node.p.x,
                                                               reg.nodes[other].p.z - node.p.z));
                    const float maxGrade = (e.kind == RoadClass::Arterial || e.kind == RoadClass::UrbanStreet) ? 0.12f : 0.145f;
                    const float clamped = std::clamp(node.p.y, reg.nodes[other].p.y - len * maxGrade,
                                                     reg.nodes[other].p.y + len * maxGrade);
                    const float w = 1.0f / std::max(4.f, len);
                    sumY += std::lerp(reg.nodes[other].p.y, clamped, 0.5f) * w;
                    sumW += w;
                }
                node.p.y = sumY / sumW;
            }
        }
        // Relaxation alone is a preference. Project the remaining excess rise
        // onto movable endpoints while preserving authored anchors and ports.
        for (int pass=0;pass<512;++pass) {
            float worst=0.f;
            for (const auto& edge : reg.edges) {
                auto& a=reg.nodes[edge.from]; auto& b=reg.nodes[edge.to];
                const int movable=int(!a.pinned)+int(!b.pinned);
                if (!movable) continue;
                const float limit=(edge.kind==RoadClass::Arterial || edge.kind==RoadClass::UrbanStreet ? .076f : .092f)
                                  *std::hypot(b.p.x-a.p.x,b.p.z-a.p.z);
                const float rise=b.p.y-a.p.y;
                const float excess=rise-std::clamp(rise,-limit,limit);
                worst=std::max(worst,std::abs(excess));
                if (!a.pinned) a.p.y+=excess/movable;
                if (!b.pinned) b.p.y-=excess/movable;
            }
            if (worst<.0005f) break;
        }
    }
};

struct LotPlanner {
    MacroRegion& reg;
    std::uint32_t seed;
    std::array<unsigned, regionChunks * regionChunks> chunkSlotCursor{};

    bool isClearForLot(Vec3 center, float yaw, Vec3 half) const {
        if (center.x < reg.origin.x + 24.f || center.x > reg.origin.x + regionSize - 24.f ||
            center.z < reg.origin.z + 24.f || center.z > reg.origin.z + regionSize - 24.f)
            return false;
        if (reg.rx == 0 && reg.rz == 0) {
            // Keep starter yard (0,0), relay (0,4), and ridge lots untouched
            if (center.x > -16.f && center.x < 46.f && center.z > -16.f && center.z < 46.f) return false;
            if (center.x > -14.f && center.x < 44.f && center.z > 118.f && center.z < 172.f) return false;
            if (center.x > 110.f && center.x < 218.f && center.z > 32.f && center.z < 222.f) return false;
        }
        // Must clear all road edges (+ sidewalk clearance)
        const float pad = std::max(half.x, half.z) + 1.5f;
        for (const auto& e : reg.edges) {
            const Vec3 a = reg.nodes[e.from].p, b = reg.nodes[e.to].p;
            const float minX = std::min(a.x, b.x) - e.halfWidth - pad - 3.f;
            const float maxX = std::max(a.x, b.x) + e.halfWidth + pad + 3.f;
            const float minZ = std::min(a.z, b.z) - e.halfWidth - pad - 3.f;
            const float maxZ = std::max(a.z, b.z) + e.halfWidth + pad + 3.f;
            if (center.x < minX || center.x > maxX || center.z < minZ || center.z > maxZ) continue;
            const float d = std::sqrt(distSqPointSegXZ(center, a, b));
            const float req = e.halfWidth + (e.sidewalk ? 2.1f : 0.7f);
            if (distPointOBB(a, center, yaw, half) < req || distPointOBB(b, center, yaw, half) < req) return false;
            // Sample 5 points along segment against OBB
            for (int s = 0; s <= 4; ++s) {
                const Vec3 sp = a + (b - a) * (static_cast<float>(s) * 0.25f);
                if (distPointOBB(sp, center, yaw, half) < req) return false;
            }
            if (d < req + 0.5f) return false;
        }
        // Must clear all existing lots
        for (const auto& other : reg.lots) {
            const float sumR = std::hypot(half.x, half.z) + std::hypot(other.half.x, other.half.z) + 2.4f;
            if (std::hypot(center.x - other.center.x, center.z - other.center.z) > sumR) continue;
            if (distPointOBB(other.center, center, yaw, {half.x + other.half.x * 0.7f + 1.4f, 0,
                                                         half.z + other.half.z * 0.7f + 1.4f}) < 0.8f)
                return false;
            if (distPointOBB(center, other.center, other.yaw, {other.half.x + half.x * 0.7f + 1.4f, 0,
                                                               other.half.z + half.z * 0.7f + 1.4f}) < 0.8f)
                return false;
        }
        return true;
    }

    bool tryAddLot(Vec3 center, Vec3 access, BuildingArchetype arch, unsigned floors,
                   Vec3 half, std::uint64_t lotSeed, bool isPark = false) {
        const ChunkKey owner = chunkAt(center);
        if (owner.x < reg.rx * regionChunks + regionOriginChunkOffset ||
            owner.x >= (reg.rx + 1) * regionChunks + regionOriginChunkOffset ||
            owner.z < reg.rz * regionChunks + regionOriginChunkOffset ||
            owner.z >= (reg.rz + 1) * regionChunks + regionOriginChunkOffset)
            return false;
        const unsigned bIdx = bucketIndex(reg.rx, reg.rz, owner);
        if (chunkSlotCursor[bIdx] >= buildingLotsPerChunk) return false;
        const Vec3 dir = unit(Vec3{access.x - center.x, 0, access.z - center.z});
        const float yaw = length(dir) > 0.01f ? std::atan2(-dir.x, -dir.z) : 0.f;
        if (!isClearForLot(center, yaw, half)) return false;

        // Compute base elevation & minimum corner terrain height for stepped hillside foundations
        // Snap access onto nearest rationalized road edge so driveway & lot match final Hermite road grade
        float aY = elevationField(seed, access.x, access.z);
        Vec3 snappedAccess = access;
        float bestAccessD2 = 1e9f;
        for (const auto& e : reg.edges) {
            if (e.kind == RoadClass::Driveway) continue;
            float t = 0.f;
            const auto& na = reg.nodes[e.from];
            const auto& nb = reg.nodes[e.to];
            const float d2 = distSqPointSegXZ(access, na.p, nb.p, &t);
            if (d2 < bestAccessD2) {
                bestAccessD2 = d2;
                const Vec3 p = na.p + (nb.p - na.p) * t;
                const float ry = evalEdgeY(e, na.p, nb.p, t);
                snappedAccess = {p.x, ry, p.z};
                aY = ry;
            }
        }
        const Quat q = yawRotation(yaw);
        float low = 1e9f, high = -1e9f;
        for (int iz = -4; iz <= 4; ++iz) for (int ix = -4; ix <= 4; ++ix) {
            const Vec3 point = center + rotate(q, {half.x * ix / 4.f, 0, half.z * iz / 4.f});
            const float y = elevationField(seed, point.x, point.z);
            low = std::min(low, y);
            high = std::max(high, y);
        }
        float lowRoad = low;
        for (float cx : {-half.x, half.x}) for (float cz : {-half.z, half.z}) {
            const Vec3 cp = center + rotate(q, {cx, 0, cz});
            const int sx = static_cast<int>(std::floor(cp.x / spacing)) * static_cast<int>(spacing);
            const int sz = static_cast<int>(std::floor(cp.z / spacing)) * static_cast<int>(spacing);
            for (int dz : {0, 2}) for (int dx : {0, 2}) {
                const float gx = static_cast<float>(sx + dx), gz = static_cast<float>(sz + dz);
                const ChunkKey ck = chunkAt({gx, 0, gz});
                const int lx = ck.x - (reg.rx * regionChunks + regionOriginChunkOffset);
                const int lz = ck.z - (reg.rz * regionChunks + regionOriginChunkOffset);
                if (lx >= 0 && lx < regionChunks && lz >= 0 && lz < regionChunks) {
                    const unsigned gbIdx = static_cast<unsigned>(lz * regionChunks + lx);
                    lowRoad = std::min(lowRoad, sampleRoadGrade(seed, reg, gbIdx, gx, gz));
                }
            }
        }
        std::array<float, 4> sideGroundY{-1e9f, -1e9f, -1e9f, -1e9f};
        for (float d : {1.5f, 2.5f, 3.5f}) {
            for (int k = -2; k <= 2; ++k) {
                const float u = static_cast<float>(k) * 0.5f;
                const std::array<Vec3, 4> pts{
                    center + rotate(q, {-half.x - d, 0, half.z * u}),
                    center + rotate(q, {half.x + d, 0, half.z * u}),
                    center + rotate(q, {half.x * u, 0, half.z + d}),
                    center + rotate(q, {half.x * u, 0, -half.z - d}),
                };
                for (size_t s = 0; s < 4; ++s) {
                    sideGroundY[s] = std::max(sideGroundY[s], elevationField(seed, pts[s].x, pts[s].z));
                }
            }
        }
        const Vec3 entry = center + rotate(q, {0,0,-half.z-1.25f});
        const float approach = std::hypot(entry.x-snappedAccess.x, entry.z-snappedAccess.z);
        const float midpoint = (low+high)*.5f + (arch == BuildingArchetype::HillsideDwelling ? .22f : 0.f);
        center.y = std::clamp(midpoint, aY - .095f*approach, aY + .095f*approach);

        NetworkLot lot{};
        lot.lotIndex = static_cast<unsigned>(reg.lots.size());
        lot.localSlotIdx = chunkSlotCursor[bIdx]++;
        lot.ownerChunk = owner;
        lot.seed = lotSeed;
        lot.center = center;
        lot.access = snappedAccess;
        lot.yaw = yaw;
        lot.half = half;
        lot.archetype = arch;
        lot.floors = floors;
        lot.minCornerY = std::min({low, lowRoad, center.y});
        lot.maxCornerY = std::max(high, center.y);
        lot.sideGroundY = sideGroundY;
        lot.isPark = isPark;
        reg.lots.push_back(lot);
        reg.ownedLotBuckets[bIdx].push_back(lot.lotIndex);
        return true;
    }
};

float sampleWorldTerrain(std::uint32_t seed, int wx, int wz, const MacroRegion* hint = nullptr);

void buildMacroRegion(std::uint32_t seed, int rx, int rz, MacroRegion& reg) {
    reg.seed = seed;
    reg.rx = rx;
    reg.rz = rz;
    const float ox = static_cast<float>(rx * regionChunks + regionOriginChunkOffset) * chunkSize;
    const float oz = static_cast<float>(rz * regionChunks + regionOriginChunkOffset) * chunkSize;
    reg.origin = {ox, 0, oz};
    GraphBuilder gb{reg, seed};
    std::array<bool, 33 * 33> usedCells{};

    // 1. Add symmetric boundary port stubs on all 4 borders
    struct Anchor { Vec3 p; float width; RoadClass kind; bool connect; };
    std::vector<Anchor> portAnchors;
    auto addPortStubs = [&](int prx, int prz, bool northEdge, float sign) {
        const Vec3 nVec = northEdge ? Vec3{0, 0, sign} : Vec3{sign, 0, 0};
        for (const auto& port : edgePorts(seed, prx, prz, northEdge)) {
            const float maxRise = (port.kind == RoadClass::Arterial ? 0.075f : 0.090f) * 22.f;
            const Vec3 inside = port.pos + nVec * 22.f;
            Vec3 outside = port.pos - nVec * 22.f;
            outside.y = std::clamp(elevationField(seed, outside.x, outside.z),
                                   port.pos.y - maxRise, port.pos.y + maxRise);
            const float inY = std::clamp(elevationField(seed, inside.x, inside.z),
                                         port.pos.y - maxRise, port.pos.y + maxRise);
            const unsigned nOut = gb.addNode(outside, true);
            const unsigned nEdge = gb.addNode(port.pos, true);
            const unsigned nIn = gb.addNode({inside.x, inY, inside.z}, false);
            gb.addEdge(nOut, nEdge, port.halfWidth, port.kind, false);
            gb.addEdge(nEdge, nIn, port.halfWidth, port.kind, false);
            portAnchors.push_back({reg.nodes[nIn].p, port.halfWidth, port.kind, true});
        }
    };
    addPortStubs(rx, rz - 1, true, +1.f);   // South border (inward +Z)
    addPortStubs(rx, rz, true, -1.f);       // North border (inward -Z)
    addPortStubs(rx - 1, rz, false, +1.f);  // West border (inward +X)
    addPortStubs(rx, rz, false, -1.f);      // East border (inward -X)

    // 2. Preserved Region (0,0) starter yard, relay, and ridge arterial spine
    std::vector<Vec3> settlementHubs;
    if (rx == 0 && rz == 0) {
        reg.settlements.push_back({"Starter Yard", SettlementType::Starter, {16.f, 0.f, 16.f}, 42.f, {0, 0}, {0, 0}});
        // Pin interior arterial spine anchors along x=25.5, z=25.5, x=121.5, z=121.5 (keep boundary nIn stubs unpinned for grade clamping)
        auto pinY = [&](float x, float z) { return Vec3{x, elevationField(seed, x, z), z}; };
        const std::vector<Vec3> x25{
            pinY(25.5f, -106.f), pinY(25.5f, -48.f), pinY(25.5f, 25.5f),
            pinY(25.5f, 121.5f), pinY(25.5f, 144.f), pinY(25.5f, 228.f), pinY(25.5f, 362.f)
        };
        gb.addPolyline(x25, 3.15f, RoadClass::Arterial, false, false);
        // Relay turnout at (25.5, 144) -> (16, 144)
        gb.addPolyline({pinY(25.5f, 144.f), pinY(16.f, 144.f)}, 2.55f, RoadClass::Arterial, false, true);
        const std::vector<Vec3> z25{
            pinY(-106.f, 25.5f), pinY(-40.f, 25.5f), pinY(25.5f, 25.5f),
            pinY(121.5f, 25.5f), pinY(236.f, 25.5f), pinY(362.f, 25.5f)
        };
        gb.addPolyline(z25, 3.15f, RoadClass::Arterial, false, false);
        const std::vector<Vec3> x121{
            pinY(121.5f, -106.f), pinY(121.5f, 25.5f), pinY(121.5f, 53.f),
            pinY(121.5f, 109.f), pinY(121.5f, 121.5f), pinY(121.5f, 149.f),
            pinY(121.5f, 205.f), pinY(121.5f, 362.f)
        };
        gb.addPolyline(x121, 3.15f, RoadClass::Arterial, false, false);
        // Cross street z=121.5 across x=121.5 (creates true planar X-junction at (121.5,121.5))
        gb.addPolyline({pinY(25.5f, 121.5f), pinY(121.5f, 121.5f), pinY(218.f, 121.5f)},
                       3.15f, RoadClass::Arterial, false, true);
        for (Vec3 anchor : {pinY(25.5f, 25.5f), pinY(25.5f, 121.5f), pinY(25.5f, 144.f),
                            pinY(121.5f, 25.5f), pinY(121.5f, 53.f), pinY(121.5f, 109.f),
                            pinY(121.5f, 121.5f), pinY(121.5f, 149.f), pinY(121.5f, 205.f)}) {
            gb.addNode(anchor, true);
        }

        // Lower & Upper Ridge curved lanes + lot access driveways
        for (bool upper : {false, true}) {
            std::vector<Vec3> curve;
            for (unsigned i = 0; i <= ridgeRoadSteps; ++i) {
                Vec3 pt = upper ? upperRidgeRoadPoint(seed, i) : ridgeRoadPoint(seed, i);
                if (i == 0 || i == ridgeRoadSteps) pt.y = elevationField(seed, pt.x, pt.z);
                else pt.y = preservedRidgeHeight(seed, pt.x, pt.z, upper, elevationField(seed, pt.x, pt.z));
                curve.push_back(pt);
            }
            for(size_t i=1;i<curve.size();++i)
                gb.addEdge(gb.addNode(curve[i-1],true),gb.addNode(curve[i],true),upper?2.85f:3.25f,RoadClass::RidgeLane);
            for (bool wk : {false, true}) {
                const auto lot = upper ? upperRidgeLot(seed, wk) : ridgeLot(seed, wk);
                const Vec3 front = lot.center + Vec3{0, 0, (lot.workshop ? 1.f : -1.f) * (lot.half.z + 1.2f)};
                gb.addPolyline({lot.access, front}, lot.workshop ? 2.2f : 1.15f, RoadClass::Driveway, false, true);
            }
        }
        settlementHubs.push_back(pinY(25.5f, 25.5f));
        settlementHubs.push_back(pinY(218.f, 121.5f));
        settlementHubs.push_back(pinY(121.5f, 205.f));
        settlementHubs.push_back(pinY(25.5f, 228.f));
        settlementHubs.push_back(pinY(121.5f, -48.f));
    }

    // 3. Plan settlements for this MacroRegion
    struct PlannedSettlement {
        SettlementType type;
        StreetStyle style;
        Vec3 center;
        float radius;
        std::uint64_t seed;
        std::string name;
        std::vector<Vec3> gateNodes;
    };
    std::vector<PlannedSettlement> plans;
    const Rng regionRng{hash2(seed, netSettleStream, rx, rz)};
    if (rx == 0 && rz == 0) {
        auto addS = [&](unsigned idx, SettlementType t, StreetStyle st, float cx, float cz, float rad) {
            const std::uint64_t s = hash2(seed, netSettleStream ^ (idx * 0x9e37ULL), rx, rz);
            const Rng r{s};
            const Vec3 c{cx + r.range(0, -10.f, 10.f), 0.f, cz + r.range(1, -10.f, 10.f)};
            plans.push_back({t, st, {c.x, elevationField(seed, c.x, c.z), c.z}, rad, s, settlementName(s, t), {}});
        };
        addS(1, SettlementType::CityDistrict, regionRng.pick(1, 2) ? StreetStyle::Grid : StreetStyle::Mixed, -66.f, 114.f, 52.f);
        addS(2, SettlementType::Town, regionRng.pick(2, 2) ? StreetStyle::Radial : StreetStyle::Mixed, 62.f, 286.f, 48.f);
        addS(3, SettlementType::HillsideVillage, StreetStyle::OrganicHillside, 286.f, 134.f, 54.f);
        addS(4, SettlementType::Industrial, StreetStyle::IndustrialLoop, 76.f, -66.f, 40.f);
        addS(5, SettlementType::Hamlet, StreetStyle::Spur, -66.f, -64.f, 34.f);
        addS(6, SettlementType::FarmRoadside, StreetStyle::Spur, 294.f, 292.f, 36.f);
        addS(7, SettlementType::FarmRoadside, StreetStyle::Spur, 292.f, -62.f, 34.f);
    } else {
        // Seeded 3x2 macro-grid of diverse settlements for all outer regions
        static constexpr std::array<SettlementType, 6> pool{
            SettlementType::CityDistrict, SettlementType::Town, SettlementType::HillsideVillage,
            SettlementType::Industrial, SettlementType::Hamlet, SettlementType::FarmRoadside
        };
        for (int gy = 0; gy < 2; ++gy) {
            for (int gx = 0; gx < 3; ++gx) {
                const unsigned idx = static_cast<unsigned>(gy * 3 + gx);
                const std::uint64_t s = hash2(seed, netSettleStream ^ (idx * 0x9e37ULL), rx, rz);
                const Rng r{s};
                if (idx == 5 && r.unit(9) < 0.25f) continue;
                const float cx = ox + 92.f + gx * 164.f + r.range(0, -24.f, 24.f);
                const float cz = oz + 128.f + gy * 256.f + r.range(1, -36.f, 36.f);
                const auto type = pool[(idx + regionRng.pick(0, 6)) % pool.size()];
                const StreetStyle style =
                    type == SettlementType::CityDistrict ? (r.pick(2, 2) ? StreetStyle::Grid : StreetStyle::Mixed) :
                    type == SettlementType::Town ? (r.pick(2, 2) ? StreetStyle::Radial : StreetStyle::Mixed) :
                    type == SettlementType::HillsideVillage ? StreetStyle::OrganicHillside :
                    type == SettlementType::Industrial ? StreetStyle::IndustrialLoop : StreetStyle::Spur;
                const float rad = type == SettlementType::CityDistrict ? 52.f :
                                  type == SettlementType::Town ? 46.f :
                                  type == SettlementType::HillsideVillage ? 50.f : 36.f;
                plans.push_back({type, style, {cx, elevationField(seed, cx, cz), cz}, rad, s, settlementName(s, type), {}});
            }
        }
    }

    // 4. Generate internal street networks for each settlement & record SettlementInfo
    LotPlanner lp{reg, seed};
    auto addStreet = [&](Vec3 a, Vec3 b, float w, RoadClass k, bool sw) {
        a.y = elevationField(seed, a.x, a.z);
        b.y = elevationField(seed, b.x, b.z);
        gb.addPolyline({a, b}, w, k, sw, false);
    };

    struct BlockCandidate {
        Vec3 center;
        Vec3 half;
        float yaw;
        bool isPark;
        std::uint64_t seed;
        SettlementType parentType;
        Vec3 roadAccessA, roadAccessB;
    };
    struct PendingLot {
        Vec3 center, access;
        BuildingArchetype arch;
        unsigned floors;
        Vec3 half;
        std::uint64_t seed;
        bool isPark{};
    };
    std::vector<BlockCandidate> blocks;
    std::vector<PendingLot> pendingLots;

    for (size_t si = 0; si < plans.size(); ++si) {
        auto& st = plans[si];
        const Rng sr{st.seed};
        const float angle = st.style == StreetStyle::Grid ? sr.range(3, -0.18f, 0.18f) : sr.range(3, -0.35f, 0.35f);
        const Quat q = yawRotation(angle);
        auto pt = [&](float lx, float lz) {
            const Vec3 p = st.center + rotate(q, {lx, 0, lz});
            return Vec3{p.x, elevationField(seed, p.x, p.z), p.z};
        };

        if (st.type == SettlementType::CityDistrict) {
            // 2x2 city blocks with sidewalks and varied plaza counts
            const float bx = sr.range(4, 38.f, 45.f), bz = sr.range(5, 38.f, 45.f);
            for (float z : {-bz, 0.f, bz}) {
                addStreet(pt(-bx * 1.15f, z), pt(bx * 1.15f, z), 3.4f, RoadClass::UrbanStreet, true);
            }
            for (float x : {-bx, 0.f, bx}) {
                addStreet(pt(x, -bz * 1.15f), pt(x, bz * 1.15f), 3.4f, RoadClass::UrbanStreet, true);
            }
            st.gateNodes = {pt(bx * 1.15f, 0.f), pt(0.f, -bz * 1.15f), pt(-bx * 1.15f, 0.f), pt(0.f, bz * 1.15f)};
            const unsigned parkQuad = sr.pick(6, 4);
            const bool twoParks = sr.pick(7, 3) == 0;
            unsigned qIdx = 0;
            for (float sz : {-0.5f, 0.5f}) {
                for (float sx : {-0.5f, 0.5f}) {
                    const Vec3 bc = pt(sx * bx, sz * bz);
                    const bool park = (qIdx == parkQuad) || (twoParks && qIdx == ((parkQuad + 3u) % 4u));
                    blocks.push_back({bc, {bx * 0.5f - 4.5f, 0, bz * 0.5f - 4.5f}, angle, park,
                                      mix64(st.seed ^ qIdx), st.type, pt(sx * bx, sz > 0 ? bz : 0.f), pt(sx > 0 ? bx : 0.f, sz * bz)});
                    ++qIdx;
                }
            }
        } else if (st.type == SettlementType::Town) {
            if (st.style == StreetStyle::Radial) {
                // Central plaza ring + radial spokes + spoke-frontage lots
                constexpr int spokes = 6;
                const float rInner = sr.range(4, 15.f, 19.f);
                const float rOuter = sr.range(5, 38.f, 44.f);
                for (int k = 0; k < spokes; ++k) {
                    const float a0 = angle + 2.f * pi * static_cast<float>(k) / spokes;
                    const float a1 = angle + 2.f * pi * static_cast<float>(k + 1) / spokes;
                    const Vec3 p0{st.center.x + std::cos(a0) * rInner, 0, st.center.z + std::sin(a0) * rInner};
                    const Vec3 p1{st.center.x + std::cos(a1) * rInner, 0, st.center.z + std::sin(a1) * rInner};
                    addStreet(p0, p1, 3.1f, RoadClass::UrbanStreet, true);
                    if (k % 2 == 0) {
                        const Vec3 out{st.center.x + std::cos(a0) * rOuter, 0, st.center.z + std::sin(a0) * rOuter};
                        addStreet(p0, out, 3.1f, RoadClass::UrbanStreet, true);
                        st.gateNodes.push_back({out.x, elevationField(seed, out.x, out.z), out.z});
                        const float rSpoke = std::min(rOuter - 6.f, rInner + 19.5f);
                        const Vec3 sp{st.center.x + std::cos(a0) * rSpoke, 0, st.center.z + std::sin(a0) * rSpoke};
                        const Vec3 lat{-std::sin(a0), 0, std::cos(a0)};
                        const float side = sr.pick(20 + k, 2) ? 1.f : -1.f;
                        const BuildingArchetype sArch = (k == 2) ? BuildingArchetype::TwoStoryHouse : BuildingArchetype::DetachedHouse;
                        pendingLots.push_back({sp + lat * (side * 11.2f), sp, sArch, sArch == BuildingArchetype::TwoStoryHouse ? 2u : 1u,
                                               {4.5f, 0, 4.1f}, mix64(st.seed ^ (120 + k)), false});
                    }
                    // Place lots along outer ring sectors
                    const float am = 0.5f * (a0 + a1);
                    const float lotDist = rInner + 13.5f;
                    const Vec3 lc{st.center.x + std::cos(am) * lotDist, 0, st.center.z + std::sin(am) * lotDist};
                    const Vec3 ac{st.center.x + std::cos(am) * rInner, 0, st.center.z + std::sin(am) * rInner};
                    const BuildingArchetype arch = k == 0 ? BuildingArchetype::ShopCafe :
                                                   k == 2 ? BuildingArchetype::TwoStoryHouse :
                                                   k == 4 ? BuildingArchetype::WorkshopGarage :
                                                   BuildingArchetype::DetachedHouse;
                    const Vec3 half = arch == BuildingArchetype::ShopCafe ? Vec3{5.0f, 0, 4.4f} :
                                      arch == BuildingArchetype::WorkshopGarage ? Vec3{5.2f, 0, 4.5f} :
                                      Vec3{4.6f, 0, 4.2f};
                    pendingLots.push_back({lc, ac, arch, arch == BuildingArchetype::TwoStoryHouse ? 2u : 1u, half, mix64(st.seed ^ k), false});
                }
                // Central park pad
                pendingLots.push_back({st.center, pt(rInner, 0), BuildingArchetype::DetachedHouse, 1, {7.5f, 0, 7.5f}, mix64(st.seed ^ 99), true});
            } else {
                // Mixed town cross + loop
                const float bx = sr.range(4, 28.f, 34.f), bz = sr.range(5, 24.f, 30.f);
                addStreet(pt(-bx, 0), pt(bx, 0), 3.2f, RoadClass::UrbanStreet, true);
                addStreet(pt(0, -bz), pt(0, bz), 3.2f, RoadClass::UrbanStreet, true);
                addStreet(pt(-bx, bz), pt(bx, bz), 2.8f, RoadClass::UrbanStreet, true);
                addStreet(pt(-bx, 0), pt(-bx, bz), 2.8f, RoadClass::UrbanStreet, true);
                addStreet(pt(bx, 0), pt(bx, bz), 2.8f, RoadClass::UrbanStreet, true);
                st.gateNodes = {pt(0, -bz), pt(-bx, 0), pt(bx, 0), pt(0, bz)};
                blocks.push_back({pt(-bx * 0.5f, bz * 0.5f), {bx * 0.5f - 4.f, 0, bz * 0.5f - 4.f}, angle, false,
                                  mix64(st.seed ^ 11), st.type, pt(-bx * 0.5f, 0), pt(-bx, bz * 0.5f)});
                blocks.push_back({pt(bx * 0.5f, bz * 0.5f), {bx * 0.5f - 4.f, 0, bz * 0.5f - 4.f}, angle, true,
                                  mix64(st.seed ^ 12), st.type, pt(bx * 0.5f, 0), pt(bx, bz * 0.5f)});
            }
        } else if (st.type == SettlementType::HillsideVillage) {
            // Winding contour-following road + side spurs for varied hillside lots
            constexpr int segs = 8;
            std::vector<Vec3> curve;
            const float span = sr.range(4, 36.f, 46.f);
            for (int k = 0; k <= segs; ++k) {
                const float t = static_cast<float>(k) / segs - 0.5f;
                const float lz = t * span * 2.f;
                const float lx = std::sin(t * pi * 1.4f + sr.range(5, -0.6f, 0.6f)) * 16.f;
                curve.push_back(pt(lx, lz));
            }
            gb.addPolyline(curve, 2.75f, RoadClass::RidgeLane, false, false);
            st.gateNodes = {curve.front(), curve[curve.size() / 2], curve.back()};
            for (int k = 1; k < segs; ++k) {
                const Vec3 a = curve[k], b = curve[k + 1];
                const Vec3 dir = unit(Vec3{b.x - a.x, 0, b.z - a.z});
                const Vec3 lat{dir.z, 0, -dir.x};
                const float side = (k % 2 == 0 ? 1.f : -1.f);
                const Vec3 lotCenter = a + lat * (side * 12.8f);
                const BuildingArchetype arch = k == 4 ? BuildingArchetype::ShopCafe : BuildingArchetype::HillsideDwelling;
                const unsigned fl = (k == 2 || k == 5) ? 2u : 1u;
                pendingLots.push_back({lotCenter, a, arch, fl, {4.8f, 0, 4.4f}, mix64(st.seed ^ (k * 17)), false});
            }
        } else if (st.type == SettlementType::Industrial) {
            const float hw = sr.range(4, 22.f, 28.f), hd = sr.range(5, 18.f, 24.f);
            const std::vector<Vec3> loop{pt(-hw, -hd), pt(hw, -hd), pt(hw, hd), pt(-hw, hd), pt(-hw, -hd)};
            gb.addPolyline(loop, 3.65f, RoadClass::UrbanStreet, false, false);
            st.gateNodes = {pt(0, -hd), pt(0, hd)};
            pendingLots.push_back({pt(0, -hd + 11.5f), pt(0, -hd), BuildingArchetype::WarehouseDepot, 2, {6.8f, 0, 5.2f}, mix64(st.seed ^ 1), false});
            pendingLots.push_back({pt(-hw + 11.5f, 3.f), pt(-hw, 3.f), BuildingArchetype::WorkshopGarage, 1, {5.6f, 0, 4.6f}, mix64(st.seed ^ 2), false});
            pendingLots.push_back({pt(hw - 11.5f, 3.f), pt(hw, 3.f), BuildingArchetype::FarmRoadside, 1, {5.0f, 0, 4.2f}, mix64(st.seed ^ 3), false});
        } else if (st.type == SettlementType::Hamlet) {
            addStreet(pt(-24.f, 0), pt(0, 0), 2.85f, RoadClass::UrbanStreet, false);
            addStreet(pt(0, 0), pt(24.f, 0), 2.85f, RoadClass::UrbanStreet, false);
            addStreet(pt(0, 0), pt(0, 22.f), 2.65f, RoadClass::CountryGravel, false);
            st.gateNodes = {pt(-24.f, 0), pt(24.f, 0)};
            pendingLots.push_back({pt(-11.f, -10.5f), pt(-11.f, 0), BuildingArchetype::DetachedHouse, 1, {4.5f, 0, 4.0f}, mix64(st.seed ^ 1), false});
            pendingLots.push_back({pt(11.f, -10.5f), pt(11.f, 0), BuildingArchetype::TwoStoryHouse, 2, {4.8f, 0, 4.3f}, mix64(st.seed ^ 2), false});
            pendingLots.push_back({pt(-11.f, 11.f), pt(0, 11.f), BuildingArchetype::ShopCafe, 1, {4.8f, 0, 4.2f}, mix64(st.seed ^ 3), false});
        } else { // FarmRoadside
            addStreet(pt(-22.f, 0), pt(18.f, 0), 2.45f, RoadClass::CountryGravel, false);
            st.gateNodes = {pt(-22.f, 0), pt(18.f, 0)};
            pendingLots.push_back({pt(0.f, 11.5f), pt(0.f, 0), BuildingArchetype::FarmRoadside, 2, {5.8f, 0, 4.8f}, mix64(st.seed ^ 1), false});
            pendingLots.push_back({pt(-12.f, -10.5f), pt(-12.f, 0), BuildingArchetype::DetachedHouse, 1, {4.4f, 0, 3.8f}, mix64(st.seed ^ 2), false});
        }

        const ChunkKey minC = chunkAt({st.center.x - st.radius, 0, st.center.z - st.radius});
        const ChunkKey maxC = chunkAt({st.center.x + st.radius, 0, st.center.z + st.radius});
        reg.settlements.push_back({st.name, st.type, st.center, st.radius, minC, maxC});
        if (!st.gateNodes.empty()) settlementHubs.push_back(st.gateNodes.front());
    }

    // 5. Connect all settlement gates + boundary port stubs via Prim MST + 2 extra loop links using terrain-cost A*
    std::array<float, 33 * 33> existingRoadDist{};
    {
        constexpr int G = 33;
        constexpr float step = 14.5f;
        const float gox = reg.origin.x + 24.f, goz = reg.origin.z + 24.f;
        for (int gz = 0; gz < G; ++gz) {
            for (int gx = 0; gx < G; ++gx) {
                const Vec3 gp{gox + gx * step, 0.f, goz + gz * step};
                float bestD2 = 1e9f;
                for (const auto& e : reg.edges) {
                    if (e.kind == RoadClass::Driveway) continue;
                    bestD2 = std::min(bestD2, distSqPointSegXZ(gp, reg.nodes[e.from].p, reg.nodes[e.to].p));
                }
                existingRoadDist[gz * G + gx] = std::sqrt(bestD2);
            }
        }
    }
    std::vector<Anchor> graphTargets = portAnchors;
    for (const auto& st : plans) {
        if (st.gateNodes.empty()) continue;
        const float w = (st.type == SettlementType::FarmRoadside || st.type == SettlementType::Hamlet) ? 2.45f : 3.15f;
        const RoadClass rc = (st.type == SettlementType::FarmRoadside) ? RoadClass::CountryGravel : RoadClass::Arterial;
        graphTargets.push_back({st.gateNodes.front(), w, rc, true});
    }
    if (rx == 0 && rz == 0) {
        for (const auto& hub : settlementHubs) {
            graphTargets.push_back({hub, 3.15f, RoadClass::Arterial, true});
        }
    }
    auto onRegion00Spine = [](Vec3 p) {
        if (std::abs(p.x - 25.5f) < 1.f && p.z >= -107.f && p.z <= 363.f) return true;
        if (std::abs(p.x - 121.5f) < 1.f && p.z >= -107.f && p.z <= 363.f) return true;
        if (std::abs(p.z - 25.5f) < 1.f && p.x >= -107.f && p.x <= 363.f) return true;
        if (std::abs(p.z - 121.5f) < 1.f && p.x >= 25.f && p.x <= 219.f) return true;
        return false;
    };
    if (graphTargets.size() >= 2) {
        const size_t n = graphTargets.size();
        std::vector<bool> inTree(n, false);
        inTree[0] = true;
        std::vector<std::pair<size_t, size_t>> links;
        for (size_t step = 1; step < n; ++step) {
            float bestD = 1e9f;
            size_t bestU = 0, bestV = 0;
            for (size_t u = 0; u < n; ++u) if (inTree[u]) {
                for (size_t v = 0; v < n; ++v) if (!inTree[v]) {
                    const float d = std::hypot(graphTargets[u].p.x - graphTargets[v].p.x,
                                               graphTargets[u].p.z - graphTargets[v].p.z);
                    if (d < bestD) { bestD = d; bestU = u; bestV = v; }
                }
            }
            inTree[bestV] = true;
            links.emplace_back(bestU, bestV);
        }
        // Add 2 short non-tree loop chords for alternate driving routes
        for (size_t extra = 0; extra < 2; ++extra) {
            float bestD = 1e9f;
            std::pair<size_t, size_t> bestPair{0, 0};
            for (size_t u = 0; u < n; ++u) for (size_t v = u + 1; v < n; ++v) {
                const bool already = std::any_of(links.begin(), links.end(), [&](auto pr) {
                    return (pr.first == u && pr.second == v) || (pr.first == v && pr.second == u);
                });
                if (already) continue;
                const Vec3& pu = graphTargets[u].p;
                const Vec3& pv = graphTargets[v].p;
                if (rx == 0 && rz == 0) {
                    if (onRegion00Spine(pu) && onRegion00Spine(pv)) continue;
                    if (distSqPointSegXZ({121.5f, 0.f, 121.5f}, pu, pv) < 28.f * 28.f) continue;
                    if (distSqPointSegXZ({16.f, 0.f, 16.f}, pu, pv) < 34.f * 34.f) continue;
                }
                const float d = std::hypot(pu.x - pv.x, pu.z - pv.z);
                if (d > 48.f && d < bestD) { bestD = d; bestPair = {u, v}; }
            }
            if (bestPair.first != bestPair.second) links.push_back(bestPair);
        }
        for (const auto [u, v] : links) {
            const auto& A = graphTargets[u];
            const auto& B = graphTargets[v];
            if (std::hypot(A.p.x - B.p.x, A.p.z - B.p.z) < 4.f) continue;
            // In Region (0,0), skip direct A* between already-connected spine points
            if (rx == 0 && rz == 0 && onRegion00Spine(A.p) && onRegion00Spine(B.p)) continue;
            const bool country = (A.kind == RoadClass::CountryGravel && B.kind == RoadClass::CountryGravel);
            const float w = country ? 2.45f : 3.15f;
            const RoadClass rc = country ? RoadClass::CountryGravel : RoadClass::Arterial;
            const auto poly = gb.routeTerrain(A.p, B.p, usedCells, existingRoadDist, true);
            gb.addPolyline(poly, w, rc, false, false);
        }
    }

    // 6. Rationalize graph: split X-crossings, snap T-junctions, clamp & smooth elevations
    gb.rationalize();
    // Compute pre-driveway road Hermite slopes and buckets so lot access snapping & corner grading match road cuts
    computeRoadHermite(reg);
    rebuildEdgeBuckets(reg);

    // 7. Place all deferred lots & urban/town blocks AFTER rationalization, and connect driveway stubs
    for (const auto& pl : pendingLots) {
        lp.tryAddLot(pl.center, pl.access, pl.arch, pl.floors, pl.half, pl.seed, pl.isPark);
    }
    for (const auto& blk : blocks) {
        if (blk.isPark) {
            lp.tryAddLot(blk.center, blk.roadAccessA, BuildingArchetype::DetachedHouse, 1,
                         {std::min(blk.half.x, 9.f), 0, std::min(blk.half.z, 9.f)}, blk.seed, true);
            continue;
        }
        const Quat q = yawRotation(blk.yaw);
        const Rng br{blk.seed};
        const bool isCity = blk.parentType == SettlementType::CityDistrict;
        const float offX = std::max(5.5f, (blk.half.x - 2.f)*.5f);
        const float offZ = std::max(5.5f, (blk.half.z - 2.f)*.5f);
        const std::array<std::pair<Vec3, Vec3>, 4> quads{{
            {{-offX, 0, -offZ}, br.pick(0, 2) ? Vec3{-offX, 0, -blk.half.z - 4.5f} : Vec3{-blk.half.x - 4.5f, 0, -offZ}},
            {{ offX, 0, -offZ}, br.pick(1, 2) ? Vec3{ offX, 0, -blk.half.z - 4.5f} : Vec3{ blk.half.x + 4.5f, 0, -offZ}},
            {{-offX, 0,  offZ}, br.pick(2, 2) ? Vec3{-offX, 0,  blk.half.z + 4.5f} : Vec3{-blk.half.x - 4.5f, 0,  offZ}},
            {{ offX, 0,  offZ}, br.pick(3, 2) ? Vec3{ offX, 0,  blk.half.z + 4.5f} : Vec3{ blk.half.x + 4.5f, 0,  offZ}},
        }};
        for (unsigned qi = 0; qi < 4; ++qi) {
            const Vec3 c = blk.center + rotate(q, quads[qi].first);
            const Vec3 a = blk.center + rotate(q, quads[qi].second);
            const std::uint64_t ls = mix64(blk.seed ^ (qi * 31u + 7u));
            const Rng lr{ls};
            BuildingArchetype arch = BuildingArchetype::DetachedHouse;
            unsigned floors = 1;
            Vec3 half{4.4f, 0, 4.0f};
            if (isCity) {
                const unsigned pick = lr.pick(0, 5);
                if (pick <= 1) { arch = BuildingArchetype::ApartmentOffice; floors = lr.pick(1, 2) ? 3u : 2u; half = {5.2f, 0, 4.6f}; }
                else if (pick == 2) { arch = BuildingArchetype::ShopCafe; floors = lr.pick(1, 2) ? 2u : 1u; half = {4.8f, 0, 4.3f}; }
                else if (pick == 3) { arch = BuildingArchetype::TwoStoryHouse; floors = 2; half = {4.6f, 0, 4.2f}; }
                else { arch = BuildingArchetype::WorkshopGarage; floors = 1; half = {4.9f, 0, 4.3f}; }
            } else {
                const unsigned pick = lr.pick(0, 4);
                if (pick == 0) { arch = BuildingArchetype::ShopCafe; floors = 1; half = {4.7f, 0, 4.2f}; }
                else if (pick == 1) { arch = BuildingArchetype::TwoStoryHouse; floors = 2; half = {4.6f, 0, 4.1f}; }
                else { arch = BuildingArchetype::DetachedHouse; floors = 1; half = {4.3f, 0, 3.9f}; }
            }
            lp.tryAddLot(c, a, arch, floors, half, ls, false);
        }
    }
    // Driveways terminate on the nearest street. Split that street edge at access
    // first while preserving the exact cubic Hermite road profile, then attach driveways.
    const size_t preDrivewayEdgeCount = reg.edges.size();
    std::vector<std::vector<std::pair<float, unsigned>>> accessCuts(preDrivewayEdgeCount);
    std::vector<unsigned> lotAccessNode(reg.lots.size(), unsigned(-1));
    for (size_t li = 0; li < reg.lots.size(); ++li) {
        const auto& lot = reg.lots[li];
        if (lot.isPark) continue;
        const unsigned n = gb.addNode(lot.access, false, 0.08f);
        lotAccessNode[li] = n;
        for (size_t i = 0; i < preDrivewayEdgeCount; ++i) {
            const auto& edge = reg.edges[i];
            if (edge.from == n || edge.to == n || edge.kind == RoadClass::Driveway) continue;
            float t = 0.f;
            const auto& na = reg.nodes[edge.from];
            const auto& nb = reg.nodes[edge.to];
            if (distSqPointSegXZ(lot.access, na.p, nb.p, &t) > .0064f || t <= 0.005f || t >= 0.995f) continue;
            reg.nodes[n].p.y = evalEdgeY(edge, na.p, nb.p, t);
            accessCuts[i].emplace_back(t, n);
            break;
        }
    }
    for (size_t i = 0; i < preDrivewayEdgeCount; ++i) {
        if (accessCuts[i].empty()) continue;
        const RoadEdge orig = reg.edges[i];
        const Vec3 a = reg.nodes[orig.from].p, b = reg.nodes[orig.to].p;
        std::sort(accessCuts[i].begin(), accessCuts[i].end(),
                  [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });
        std::vector<std::pair<float, unsigned>> pts{{0.f, orig.from}};
        for (const auto& [t, nid] : accessCuts[i]) {
            if (nid != pts.back().second && t > pts.back().first + 1e-4f) {
                pts.emplace_back(t, nid);
            }
        }
        if (pts.back().second != orig.to) pts.emplace_back(1.f, orig.to);
        if (pts.size() < 2) continue;

        auto makeSubEdge = [&](float t0, unsigned u, float t1, unsigned v) {
            RoadEdge sub = orig;
            sub.from = u;
            sub.to = v;
            const float dt = t1 - t0;
            sub.length = std::max(.01f, orig.length * dt);
            sub.flareFrom = 0.f;
            sub.flareTo = 0.f;
            sub.riseFrom = dt * evalEdgeSlopeT(orig, a, b, t0);
            sub.riseTo = dt * evalEdgeSlopeT(orig, a, b, t1);
            return sub;
        };
        reg.edges[i] = makeSubEdge(pts[0].first, pts[0].second, pts[1].first, pts[1].second);
        for (size_t k = 1; k + 1 < pts.size(); ++k) {
            reg.edges.push_back(makeSubEdge(pts[k].first, pts[k].second, pts[k + 1].first, pts[k + 1].second));
        }
    }
    for (size_t li = 0; li < reg.lots.size(); ++li) {
        const auto& l = reg.lots[li];
        if (l.isPark) continue;
        const Vec3 front = l.center + rotate(yawRotation(l.yaw), {0, 0, -(l.half.z + 1.25f)});
        const unsigned an = lotAccessNode[li];
        const Vec3 ap = reg.nodes[an].p;
        const float d = std::hypot(front.x - ap.x, front.z - ap.z);
        if (d > 1.5f && d < 18.f) {
            const float w = (l.archetype == BuildingArchetype::WarehouseDepot || l.archetype == BuildingArchetype::WorkshopGarage) ? 2.1f : 1.15f;
            const RoadClass dk = (l.archetype == BuildingArchetype::FarmRoadside) ? RoadClass::CountryGravel : RoadClass::Driveway;
            const unsigned fn = gb.addNode({front.x, l.center.y, front.z}, false, 0.08f);
            if (an != fn) {
                RoadEdge drv{an, fn, w, dk, false};
                drv.length = d;
                drv.propertyAccess = true;
                reg.edges.push_back(drv);
            }
        }
    }
    for(auto& n:reg.nodes)n.edges.clear();
    for(unsigned i=0;i<reg.edges.size();++i){
        reg.nodes[reg.edges[i].from].edges.push_back(i);
        reg.nodes[reg.edges[i].to].edges.push_back(i);
    }
    // Border stubs are mirrored in the adjacent region. Never cap them.
    for(auto& node:reg.nodes){
        const float x=node.p.x-ox,z=node.p.z-oz;
        const float margin=std::min({x,z,regionSize-x,regionSize-z});
        if(margin<.1f){node.end=RoadEnd::Boundary;continue;}
        unsigned roads=0,street=0;
        for(unsigned i:node.edges)if(reg.edges[i].through()){street=i;++roads;}
        if(!roads){node.end=RoadEnd::Access;continue;}
        if(roads!=1)continue;
        const auto& e=reg.edges[street];
        node.end=RoadEnd::Parking;
        if(margin<12.f||e.length<8.f||inPreservedRegion00Anchor(node.p.x,node.p.z))continue;
        float radius=e.kind==RoadClass::CountryGravel?5.4f:6.2f;
        for(const auto& lot:reg.lots)
            radius=std::min(radius,distPointOBB(node.p,lot.center,lot.yaw,lot.half)-1.8f);
        if(radius<5.f)continue;
        node.courtRadius=radius;
        node.end=RoadEnd::TurningHead;
    }
    // Mark the entire inbound branch, including short tessellated pieces.
    // An outward trip from parking remains valid.
    for(unsigned i=0;i<reg.nodes.size();++i){
        if(reg.nodes[i].end!=RoadEnd::Parking)continue;
        unsigned node=i,previous=unsigned(reg.edges.size());
        while(true){
            unsigned next=unsigned(reg.edges.size()),options=0;
            for(const unsigned j:reg.nodes[node].edges)
                if(j!=previous&&reg.edges[j].through()){next=j;++options;}
            if(options!=1)break;
            auto& road=reg.edges[next];
            bool& inward=road.from==node?road.parkFrom:road.parkTo;
            if(inward)break;
            inward=true;
            previous=next;
            node=road.from==node?road.to:road.from;
            if(reg.nodes[node].end!=RoadEnd::Through)break;
        }
    }
    rebuildEdgeBuckets(reg);
    auto addLotBucketRange = [&](float minX, float maxX, float minZ, float maxZ, unsigned idx) {
        const int x0 = std::clamp(chunkAt({minX, 0, 0}).x - (rx * regionChunks + regionOriginChunkOffset), 0, regionChunks - 1);
        const int x1 = std::clamp(chunkAt({maxX, 0, 0}).x - (rx * regionChunks + regionOriginChunkOffset), 0, regionChunks - 1);
        const int z0 = std::clamp(chunkAt({0, 0, minZ}).z - (rz * regionChunks + regionOriginChunkOffset), 0, regionChunks - 1);
        const int z1 = std::clamp(chunkAt({0, 0, maxZ}).z - (rz * regionChunks + regionOriginChunkOffset), 0, regionChunks - 1);
        for (int lz = z0; lz <= z1; ++lz)
            for (int lx = x0; lx <= x1; ++lx)
                reg.lotBuckets[lz * regionChunks + lx].push_back(idx);
    };
    for (unsigned li = 0; li < reg.lots.size(); ++li) {
        const auto& l = reg.lots[li];
        const float pad = std::hypot(l.half.x, l.half.z) + 10.f;
        addLotBucketRange(l.center.x - pad, l.center.x + pad, l.center.z - pad, l.center.z + pad, li);
    }
    // Finalize lot.minCornerY against post-driveway, neighbor-carved 2m terrain grid vertices
    for (int pass = 0; pass < 2; ++pass) {
        for (auto& l : reg.lots) {
            if (l.isPark) continue;
            const Quat q = yawRotation(l.yaw);
            for (int iz = -2; iz <= 2; ++iz) for (int ix = -2; ix <= 2; ++ix) {
                const Vec3 cp = l.center + rotate(q, {l.half.x * ix * 0.5f, 0.f, l.half.z * iz * 0.5f});
                const int sx = static_cast<int>(std::floor(cp.x / spacing)) * static_cast<int>(spacing);
                const int sz = static_cast<int>(std::floor(cp.z / spacing)) * static_cast<int>(spacing);
                for (int dz : {0, 2}) for (int dx : {0, 2}) {
                    const int wx = sx + dx, wz = sz + dz;
                    if (regionOfChunk(chunkAt({static_cast<float>(wx), 0.f, static_cast<float>(wz)})) == std::pair{rx, rz}) {
                        l.minCornerY = std::min(l.minCornerY, sampleWorldTerrain(seed, wx, wz, &reg));
                    }
                }
            }
        }
    }

    // 9. Register up to 2 generated non-starter POIs per MacroRegion (nearest ShopCafe + nearest residence)
    bool hasShop = false, hasHome = false;
    for (const auto& l : reg.lots) {
        if (l.isPark) continue;
        if (!hasShop && l.archetype == BuildingArchetype::ShopCafe) {
            hasShop = true;
            const Vec3 npc = l.center + rotate(yawRotation(l.yaw), {-1.4f, 0.f, -l.half.z - 1.25f});
            const Id nid = makeId(seed, l.ownerChunk, 3900u + l.localSlotIdx * 2u);
            reg.pois.push_back({NetworkPoiInfo::Kind::Shopkeeper, nid, {npc.x, l.center.y, npc.z}, l.ownerChunk,
                                buildingSlotBegin(l.localSlotIdx), buildingSlotBegin(l.localSlotIdx + 1), "Town Shopkeeper"});
        } else if (!hasHome && (l.archetype == BuildingArchetype::TwoStoryHouse || l.archetype == BuildingArchetype::HillsideDwelling)) {
            hasHome = true;
            const Vec3 npc = l.center + rotate(yawRotation(l.yaw), {1.5f, 0.f, -l.half.z - 1.25f});
            const Id nid = makeId(seed, l.ownerChunk, 3901u + l.localSlotIdx * 2u);
            reg.pois.push_back({NetworkPoiInfo::Kind::BuildingOwner, nid, {npc.x, l.center.y, npc.z}, l.ownerChunk,
                                buildingSlotBegin(l.localSlotIdx), buildingSlotBegin(l.localSlotIdx + 1), "Resident"});
        }
        if (hasShop && hasHome) break;
    }
}

float sampleWorldTerrain(std::uint32_t seed, int wx, int wz, const MacroRegion* hint) {
    const float x = static_cast<float>(wx), z = static_cast<float>(wz);
    const ChunkKey ck = chunkAt({x, 0, z});
    const auto [crx, crz] = regionOfChunk(ck);
    std::shared_ptr<const MacroRegion> owned;
    const MacroRegion* reg = hint;
    if (!reg || crx != reg->rx || crz != reg->rz) {
        owned = getRegion(seed, crx, crz);
        reg = owned.get();
    }
    const unsigned bIdx = bucketIndex(reg->rx, reg->rz, ck);
    float nonDrivewayInfluence = 0.f;
    float grade = sampleRoadGrade(seed, *reg, bIdx, x, z, &nonDrivewayInfluence);
    // Every terrain triangle touching an interior must be below its floor,
    // including triangles whose grid vertices are just outside a rotated wall,
    // plus an uphill retaining wall setback (~1.2m outside wall) and smooth entrance apron.
    float lotWeight = 0.f, weightSum = 0.f, heightSum = 0.f;
    float ceiling = 1e9f;
    for (unsigned li : reg->lotBuckets[bIdx]) {
        const auto& lot = reg->lots[li];
        const float d = signedDistOBB({x, 0, z}, lot.center, lot.yaw, lot.half);
        const Vec3 apron = lot.center + rotate(yawRotation(lot.yaw), {0, 0, -lot.half.z - 1.25f});
        const float landing = distPointOBB({x, 0, z}, apron, lot.yaw, {2.2f, 0, 1.5f});
        const float dEff = lot.isPark ? d : std::min(d, landing);
        const bool uphillCut = !lot.isPark && grade > lot.center.y + 0.05f && nonDrivewayInfluence < 0.5f;
        const float cutSetback = uphillCut ? 3.24f : 2.84f;
        const float w = 1.f - smooth((dEff - cutSetback) / 3.5f);
        if (w <= 0.f) continue;
        float pad = lot.center.y;
        if (lot.archetype == BuildingArchetype::HillsideDwelling && !lot.isPark) {
            // Expose the downhill foundation while retaining a level landing & clean uphill cut bank.
            const float bank = std::clamp(grade, lot.minCornerY, lot.center.y);
            pad = std::lerp(lot.center.y, bank, smooth((landing - 2.84f) / 3.f));
        }
        if (!lot.isPark && (d <= 2.84f || nonDrivewayInfluence < 0.75f)) {
            ceiling = std::min(ceiling, lot.center.y + std::max(0.f, dEff - cutSetback) * .7f);
        }
        const float wRoadSafe = (d > 2.84f) ? w * std::max(0.f, 1.f - nonDrivewayInfluence) : w;
        if (wRoadSafe <= 0.f) continue;
        heightSum += wRoadSafe * pad;
        weightSum += wRoadSafe;
        lotWeight = std::max(lotWeight, wRoadSafe);
    }
    if (weightSum > 0.f) grade = std::min(ceiling, std::lerp(grade, heightSum / weightSum, lotWeight));
    // The fixed yard sits at datum. Road cut/fill can otherwise expose the underside
    // of the apron. Grade its shoulder into the road without moving lane samples.
    if(x>=-6.f&&x<24.f&&z>=-6.f&&z<24.f){
        const float edge=std::min({x+6.f,24.f-x,z+6.f,24.f-z});
        grade*=1.f-smooth(edge/2.f);
    }
    return grade;
}

// Clip raw material fields on a 0.5m fine lattice aligned to the 2m terrain grid.
// Interior 2m terrain cells emit single quads; boundary-straddling 2m cells subdivide 4x4.
constexpr int fineCells = 64;
constexpr float fineStep = chunkSize / fineCells;
using SurfaceField = std::array<std::array<float, fineCells + 1>, fineCells + 1>;

void emitClippedField(const Chunk& chunk, const SurfaceField& field, float surfaceOffset,
                      Mesh& out, std::vector<MapPatch>* survey, Vec3 surveyColor,
                      const SurfaceField* exclude1 = nullptr, const SurfaceField* exclude2 = nullptr) {
    const Vec3 origin{static_cast<float>(chunk.key.x) * chunkSize, 0, static_cast<float>(chunk.key.z) * chunkSize};
    if (survey) {
        for (int z = 0; z < fineCells; ++z) {
            int run = -1;
            for (int x = 0; x <= fineCells; ++x) {
                auto covered = [&](const SurfaceField& f) {
                    return f[z][x] + f[z + 1][x + 1] + f[z][x + 1] + f[z + 1][x] <= 0.f;
                };
                const bool hit = x < fineCells && covered(field) &&
                                 !(exclude1 && covered(*exclude1)) && !(exclude2 && covered(*exclude2));
                if (hit && run < 0) run = x;
                if (!hit && run >= 0) {
                    survey->push_back({origin + Vec3{(x + run) * fineStep * .5f, 0, (z + .5f) * fineStep},
                                       {(x - run) * fineStep * .5f, 0, fineStep * .5f}, surveyColor});
                    run = -1;
                }
            }
        }
        return;
    }

    struct Sample { Vec3 p; std::array<float, 3> d; };
    const auto sample = [&](int x, int z) {
        return Sample{origin + Vec3{x * fineStep, 0, z * fineStep},
                      {field[z][x], exclude1 ? -(*exclude1)[z][x] : -1.f,
                                    exclude2 ? -(*exclude2)[z][x] : -1.f}};
    };
    const auto faceOnTerrainTri = [&](std::array<Sample, 3> tri, int tx, int tz, bool upperTri) {
        std::array<Sample, 8> poly{}, next{};
        std::copy(tri.begin(), tri.end(), poly.begin());
        unsigned count = 3;
        const unsigned planes = exclude2 ? 3 : exclude1 ? 2 : 1;
        for (unsigned plane = 0; plane < planes; ++plane) {
            unsigned n = 0;
            for (unsigned i = 0; i < count; ++i) {
                const auto& a = poly[i];
                const auto& b = poly[(i + 1) % count];
                const float da = a.d[plane], db = b.d[plane];
                if (da <= 0.f) next[n++] = a;
                if ((da < 0.f && db > 0.f) || (da > 0.f && db < 0.f)) {
                    const float t = da / (da - db);
                    Sample cut{a.p + (b.p - a.p) * t};
                    for (unsigned k = 0; k < 3; ++k) cut.d[k] = std::lerp(a.d[k], b.d[k], t);
                    next[n++] = cut;
                }
            }
            if (n < 3) return;
            count = n;
            poly = next;
        }
        const auto at = [&](int dx, int dz) {
            return chunk.ground.vertices[(tz + dz) * (samples + 1) + tx + dx].y;
        };
        const float y00 = at(0, 0), y10 = at(1, 0), y01 = at(0, 1), y11 = at(1, 1);
        const float cellX = origin.x + tx * spacing, cellZ = origin.z + tz * spacing;
        const unsigned base = static_cast<unsigned>(out.vertices.size());
        for (unsigned i = 0; i < count; ++i) {
            auto q = poly[i].p;
            const float fx = (q.x - cellX) / spacing;
            const float fz = (q.z - cellZ) / spacing;
            q.y = surfaceOffset + (!upperTri
                ? y00 * (1.f - fx - fz) + y10 * fx + y01 * fz
                : y11 * (fx + fz - 1.f) + y10 * (1.f - fz) + y01 * (1.f - fx));
            out.vertices.push_back(q);
        }
        for (unsigned i = 2; i < count; ++i) {
            out.indices.insert(out.indices.end(), {base, base + i - 1, base + i});
        }
    };

    constexpr unsigned side = samples + 1;
    for (int tz = 0; tz < samples; ++tz) {
        for (int tx = 0; tx < samples; ++tx) {
            const int fx0 = tx * 4, fz0 = tz * 4;
            bool anyMaybeInside = false;
            bool allStrictlyInside = true;
            for (int dz = 0; dz <= 4; ++dz) {
                for (int dx = 0; dx <= 4; ++dx) {
                    const float fv = field[fz0 + dz][fx0 + dx];
                    const float e1 = exclude1 ? (*exclude1)[fz0 + dz][fx0 + dx] : 1.f;
                    const float e2 = exclude2 ? (*exclude2)[fz0 + dz][fx0 + dx] : 1.f;
                    if (fv <= 0.05f && e1 > -0.05f && e2 > -0.05f) anyMaybeInside = true;
                    if (!(fv <= 0.f && e1 > 0.f && e2 > 0.f)) allStrictlyInside = false;
                }
            }
            if (!anyMaybeInside) continue;
            if (allStrictlyInside) {
                const unsigned ga = tz * side + tx, gb = ga + 1, gc = ga + side, gd = gc + 1;
                const unsigned base = static_cast<unsigned>(out.vertices.size());
                for (unsigned gi : {ga, gb, gc, gd}) {
                    Vec3 v = chunk.ground.vertices[gi];
                    v.y += surfaceOffset;
                    out.vertices.push_back(v);
                }
                out.indices.insert(out.indices.end(), {base, base + 2, base + 1, base + 1, base + 2, base + 3});
                continue;
            }
            for (int sz = 0; sz < 4; ++sz) {
                for (int sx = 0; sx < 4; ++sx) {
                    const int x = fx0 + sx, z = fz0 + sz;
                    faceOnTerrainTri({sample(x, z), sample(x, z + 1), sample(x + 1, z)}, tx, tz, sx + sz >= 4);
                    faceOnTerrainTri({sample(x + 1, z), sample(x, z + 1), sample(x + 1, z + 1)}, tx, tz, sx + sz >= 3);
                }
            }
        }
    }
}

// Clip paint to each underlying collision triangle. Long stripes then follow
// the road grade and each chunk can upload and evict its portion independently.
void emitQuadOnGround(const Chunk& chunk, Vec3 c, Vec3 dir, Vec3 lat, float halfLen, float halfW,
                      float lift, Mesh& out) {
    const Vec3 origin=chunk.ground.vertices.front();
    const Vec3 corners[]{c-dir*halfLen-lat*halfW,c+dir*halfLen-lat*halfW,
                         c+dir*halfLen+lat*halfW,c-dir*halfLen+lat*halfW};
    const float hx=std::abs(dir.x)*halfLen+std::abs(lat.x)*halfW;
    const float hz=std::abs(dir.z)*halfLen+std::abs(lat.z)*halfW;
    const int x0=std::max(0,int(std::floor((c.x-hx-origin.x)/spacing)));
    const int z0=std::max(0,int(std::floor((c.z-hz-origin.z)/spacing)));
    const int x1=std::min(samples-1,int(std::floor((c.x+hx-origin.x)/spacing)));
    const int z1=std::min(samples-1,int(std::floor((c.z+hz-origin.z)/spacing)));
    for(int z=z0;z<=z1;++z)for(int x=x0;x<=x1;++x){
        const unsigned cell=(z*samples+x)*6;
        for(unsigned tri:{cell,cell+3}){
            Vec3 t[3];
            for(unsigned j=0;j<3;++j)t[j]=chunk.ground.vertices[chunk.ground.indices[tri+j]];
            std::array<Vec3,8> polygon{}, next{};
            std::copy_n(corners,4,polygon.begin());
            unsigned count=4;
            for(unsigned j=0;j<3 && count;++j){
                const auto side=t[(j+1)%3]-t[j];
                const auto dist=[&](Vec3 v){return cross(side,v-t[j]).y;};
                unsigned n=0;
                for(unsigned i=0;i<count;++i){
                    auto a=polygon[i],b=polygon[(i+1)%count];
                    const float da=dist(a),db=dist(b);
                    if(da>=0)next[n++]=a;
                    if((da<0&&db>0)||(da>0&&db<0))next[n++]=a+(b-a)*(da/(da-db));
                }
                polygon=next;count=n;
            }
            if(count<3)continue;
            const auto normal=cross(t[1]-t[0],t[2]-t[0]);
            const auto base=unsigned(out.vertices.size());
            for(unsigned i=0;i<count;++i){
                auto v=polygon[i];v.y=t[0].y+lift-(normal.x*(v.x-t[0].x)+normal.z*(v.z-t[0].z))/normal.y;
                out.vertices.push_back(v);
            }
            for(unsigned i=2;i<count;++i)out.indices.insert(out.indices.end(),{base,base+i-1,base+i});
        }
    }
}

struct NodeMarkingTrim {
    float junctionClear{};
    float stripeTrim{};
    bool hasCrosswalkAnchor{};
};

NodeMarkingTrim computeNodeMarkingTrim(const MacroRegion& reg, unsigned nodeId, const RoadEdge& self, Vec3 dirFromNode) {
    const auto& node = reg.nodes[nodeId];
    float maxClear = 0.f;
    bool hasNonCollinear = false;
    for (unsigned ei : node.edges) {
        const auto& o = reg.edges[ei];
        if (&o == &self || o.kind == RoadClass::Driveway) continue;
        const Vec3 uo = outwardUnitXZ(reg, nodeId, ei);
        const float d = dirFromNode.x * uo.x + dirFromNode.z * uo.z;
        if (d < -0.90f) continue;
        hasNonCollinear = true;
        const float crossSin = std::max(0.45f, std::abs(dirFromNode.x * uo.z - dirFromNode.z * uo.x));
        const float curb = (o.kind == RoadClass::CountryGravel) ? 1.2f : 2.2f;
        const float clearDist = std::min(11.5f, o.halfWidth / crossSin + curb);
        maxClear = std::max(maxClear, clearDist);
    }
    if (!hasNonCollinear) return {};
    const float cwSetback = (self.kind == RoadClass::UrbanStreet) ? 2.1f : 0.4f;
    return {maxClear, maxClear + cwSetback, self.kind == RoadClass::UrbanStreet};
}

} // namespace

Id makeId(std::uint32_t seed, ChunkKey key, unsigned slot) {
    const auto prefix = 1 + mix64(seed) % 239;
    const auto x = static_cast<Id>(key.x + coordinateBias);
    const auto z = static_cast<Id>(key.z + coordinateBias);
    return (prefix << 56) | (x << 34) | (z << 12) | slot;
}

std::uint64_t hash2(std::uint64_t seed, std::uint64_t stream, int x, int z) {
    const auto h = mix64(seed ^ stream);
    return mix64(mix64(h ^ static_cast<std::uint64_t>(x)) ^ static_cast<std::uint64_t>(z));
}

std::shared_ptr<const MacroRegion> getRegion(std::uint32_t seed, int rx, int rz) {
    struct Key {
        std::uint32_t seed; int rx, rz;
        bool operator==(const Key&) const = default;
    };
    struct KeyHash {
        size_t operator()(const Key& k) const noexcept {
            return static_cast<size_t>(hash2(k.seed, 0xCA7E5001ULL, k.rx, k.rz));
        }
    };
    static std::mutex cacheMutex;
    static std::list<std::pair<Key, std::shared_ptr<const MacroRegion>>> lru;
    static std::unordered_map<Key, decltype(lru)::iterator, KeyHash> index;

    const Key key{seed, rx, rz};
    {
        std::lock_guard lock(cacheMutex);
        if (auto it = index.find(key); it != index.end()) {
            lru.splice(lru.begin(), lru, it->second);
            return it->second->second;
        }
    }
    auto built = std::make_shared<MacroRegion>();
    buildMacroRegion(seed, rx, rz, *built);
    {
        std::lock_guard lock(cacheMutex);
        if (auto it = index.find(key); it != index.end()) {
            lru.splice(lru.begin(), lru, it->second);
            return it->second->second;
        }
        lru.emplace_front(key, built);
        index[key] = lru.begin();
        while (lru.size() > 16) {
            index.erase(lru.back().first);
            lru.pop_back();
        }
    }
    return built;
}

float elevationField(std::uint32_t seed, float x, float z) {
    const float macro = 6.4f * valueNoise(seed, netFieldStream, x / 170.f, z / 170.f);
    const float hills = 3.8f * valueNoise(seed ^ 0xA0761D6478BD642FULL, terrainStream, x / 54.f, z / 54.f);
    const float detail = 1.15f * valueNoise(seed ^ 0xE7037ED1A0B428DBULL, terrainStream, x / 17.f, z / 17.f);
    float raw = macro + hills + detail;
    // Keep starter yard (0,0), relay (0,4), and spine x=25.5/121.5 z=25.5 smooth & low-grade
    const float yardDist = std::hypot(x - 16.f, z - 16.f);
    const float yardFlatten = smooth((yardDist - 26.f) / 22.f);
    const float relayDist = std::hypot(x - 14.f, z - 144.f);
    const float relayFlatten = smooth((relayDist - 18.f) / 16.f);
    const float ridgeBox = std::max(0.f, std::max(std::max(118.f - x, x - 210.f), std::max(38.f - z, z - 214.f)));
    const float ridgeFlatten = smooth(ridgeBox / 16.f);
    const float spineDist = std::min({
        z > -40.f && z < 235.f ? std::abs(x - 25.5f) : 100.f,
        x > -20.f && x < 140.f ? std::abs(z - 25.5f) : 100.f,
        z > -20.f && z < 225.f ? std::abs(x - 121.5f) : 100.f
    });
    const float spineFlatten = smooth((spineDist - 6.f) / 16.f);
    return raw * yardFlatten * relayFlatten * ridgeFlatten * spineFlatten;
}

float terrainHeight(std::uint32_t seed, float x, float z) {
    return sampleWorldTerrain(seed, static_cast<int>(std::lround(x)), static_cast<int>(std::lround(z)));
}

float groundHeight(std::uint32_t seed, float x, float z) {
    const int sx = static_cast<int>(std::floor(x / spacing)) * static_cast<int>(spacing);
    const int sz = static_cast<int>(std::floor(z / spacing)) * static_cast<int>(spacing);
    const float u = (x - static_cast<float>(sx)) / spacing;
    const float v = (z - static_cast<float>(sz)) / spacing;
    const ChunkKey ck = chunkAt({static_cast<float>(sx) + 0.5f, 0, static_cast<float>(sz) + 0.5f});
    const auto [rx, rz] = regionOfChunk(ck);
    const auto reg = getRegion(seed, rx, rz);
    const auto b = sampleWorldTerrain(seed, sx + 2, sz, reg.get());
    const auto c = sampleWorldTerrain(seed, sx, sz + 2, reg.get());
    if (u + v <= 1.f) {
        const auto a = sampleWorldTerrain(seed, sx, sz, reg.get());
        return a + (b - a) * u + (c - a) * v;
    }
    const auto d = sampleWorldTerrain(seed, sx + 2, sz + 2, reg.get());
    return d + (b - d) * (1.f - v) + (c - d) * (1.f - u);
}

Material surfaceMaterial(std::uint32_t seed, float x, float z) {
    const ChunkKey ck = chunkAt({x, 0, z});
    const auto [rx, rz] = regionOfChunk(ck);
    const auto reg = getRegion(seed, rx, rz);
    const unsigned bIdx = bucketIndex(rx, rz, ck);

    const SurfaceValues sv = evalSurfacesAtPoint(*reg, bIdx, {x, 0, z});
    if (sv.asphalt <= 0.f) return Material::Asphalt;
    if (sv.gravel <= 0.f) return Material::Earth;
    if (sv.sidewalk <= 0.f) return Material::Stone;
    return Material::Grass;
}

void generateChunkTerrain(std::uint32_t seed, Chunk& chunk) {
    const auto [rx, rz] = regionOfChunk(chunk.key);
    const auto reg = getRegion(seed, rx, rz);
    constexpr unsigned side = samples + 1;
    chunk.ground.vertices.clear();
    chunk.ground.indices.clear();
    chunk.ground.vertices.reserve(side * side);
    chunk.ground.indices.reserve(samples * samples * 6);
    for (int z = 0; z <= samples; ++z) {
        for (int x = 0; x <= samples; ++x) {
            const int wx = (chunk.key.x * samples + x) * static_cast<int>(spacing);
            const int wz = (chunk.key.z * samples + z) * static_cast<int>(spacing);
            chunk.ground.vertices.push_back({static_cast<float>(wx), sampleWorldTerrain(seed, wx, wz, reg.get()), static_cast<float>(wz)});
        }
    }
    for (unsigned z = 0; z < samples; ++z) {
        for (unsigned x = 0; x < samples; ++x) {
            const auto a = z * side + x, b = a + 1, c = a + side, d = c + 1;
            chunk.ground.indices.insert(chunk.ground.indices.end(), {a, c, b, b, c, d});
        }
    }
}

void generateChunkSurfaces(std::uint32_t seed, Chunk& chunk, std::vector<MapPatch>* survey) {
    const auto [rx, rz] = regionOfChunk(chunk.key);
    const auto reg = getRegion(seed, rx, rz);
    const unsigned bIdx = bucketIndex(rx, rz, chunk.key);

    const Vec3 origin{static_cast<float>(chunk.key.x) * chunkSize, 0, static_cast<float>(chunk.key.z) * chunkSize};

    SurfaceField asphalt{}, gravel{}, sidewalk{};
    for (int z = 0; z <= fineCells; ++z) {
        asphalt[z].fill(100.f);
        gravel[z].fill(100.f);
        sidewalk[z].fill(100.f);
    }

    std::vector<unsigned> filletNodes;
    for (unsigned ei : reg->edgeBuckets[bIdx]) {
        const auto& e = reg->edges[ei];
        const Vec3 a = reg->nodes[e.from].p, b = reg->nodes[e.to].p;
        if (!survey && e.through()) {
            // Keep long arterials in the local navigation graph even when
            // the chunk containing the original edge midpoint is far away.
            const unsigned pieces = std::max(1u, unsigned(std::ceil(length(b - a) / 16.f)));
            for (unsigned i = 0; i < pieces; ++i) {
                auto begin = a + (b - a) * (float(i) / pieces), end = a + (b - a) * (float(i + 1) / pieces);
                if (chunkAt((begin + end) * .5f) != chunk.key) continue;
                begin.y = groundHeight(seed, begin.x, begin.z);
                end.y = groundHeight(seed, end.x, end.z);
                const auto court=[](const RoadNode& n){return n.end==RoadEnd::Parking?-1.f:n.courtRadius;};
                chunk.roads.push_back({begin,end,e.halfWidth,e.parkFrom?-1.f:i==0?court(reg->nodes[e.from]):0.f,
                    e.parkTo?-1.f:i+1==pieces?court(reg->nodes[e.to]):0.f});
            }
        }
        const float dx = b.x - a.x, dz = b.z - a.z;
        const float len = std::hypot(dx, dz);
        const float ux = len > 1e-4f ? dx / len : 1.f;
        const float uz = len > 1e-4f ? dz / len : 0.f;
        const bool trimFrom = e.sidewalk && shouldTrimSidewalkAt(*reg, e.from, e.halfWidth);
        const bool trimTo = e.sidewalk && shouldTrimSidewalkAt(*reg, e.to, e.halfWidth);
        const float pad = std::max({e.halfWidth,reg->nodes[e.from].courtRadius,reg->nodes[e.to].courtRadius}) + (e.sidewalk ? 4.0f : 2.0f);
        const int x0 = std::max(0, static_cast<int>(std::floor((std::min(a.x, b.x) - pad - origin.x) / fineStep)));
        const int z0 = std::max(0, static_cast<int>(std::floor((std::min(a.z, b.z) - pad - origin.z) / fineStep)));
        const int x1 = std::min(fineCells, static_cast<int>(std::ceil((std::max(a.x, b.x) + pad - origin.x) / fineStep)));
        const int z1 = std::min(fineCells, static_cast<int>(std::ceil((std::max(a.z, b.z) + pad - origin.z) / fineStep)));
        for (int z = z0; z <= z1; ++z) for (int x = x0; x <= x1; ++x) {
            const Vec3 wp = origin + Vec3{x * fineStep, 0, z * fineStep};
            const float d = std::sqrt(distSqPointSegXZ(wp, a, b));
            const float dRoad = pavementDistance(*reg,e,wp,d);
            if (e.kind == RoadClass::CountryGravel) gravel[z][x] = std::min(gravel[z][x], dRoad);
            else asphalt[z][x] = std::min(asphalt[z][x], dRoad);
            if (e.sidewalk && len > 1e-4f) {
                float dSw = dRoad - 1.85f;
                const float s = (wp.x - a.x) * ux + (wp.z - a.z) * uz;
                if (trimFrom) dSw = std::max(dSw, -s);
                if (trimTo) dSw = std::max(dSw, s - len);
                sidewalk[z][x] = std::min(sidewalk[z][x], dSw);
            }
        }
        for (unsigned nid : {e.from, e.to}) {
            if (reg->nodes[nid].edges.size() < 2) continue;
            if (std::find(filletNodes.begin(), filletNodes.end(), nid) == filletNodes.end()) {
                filletNodes.push_back(nid);
            }
        }
    }

    for (unsigned nid : filletNodes) {
        const Vec3 np = reg->nodes[nid].p;
        constexpr float filletPad = 12.f;
        const int x0 = std::max(0, static_cast<int>(std::floor((np.x - filletPad - origin.x) / fineStep)));
        const int z0 = std::max(0, static_cast<int>(std::floor((np.z - filletPad - origin.z) / fineStep)));
        const int x1 = std::min(fineCells, static_cast<int>(std::ceil((np.x + filletPad - origin.x) / fineStep)));
        const int z1 = std::min(fineCells, static_cast<int>(std::ceil((np.z + filletPad - origin.z) / fineStep)));
        for (int z = z0; z <= z1; ++z) for (int x = x0; x <= x1; ++x) {
            SurfaceValues sv{asphalt[z][x], gravel[z][x], sidewalk[z][x]};
            accumulateJunctionFillets(*reg, nid, origin + Vec3{x * fineStep, 0, z * fineStep}, sv);
            asphalt[z][x] = sv.asphalt;
            gravel[z][x] = sv.gravel;
            sidewalk[z][x] = sv.sidewalk;
        }
    }

    // Add park paths into sidewalk field and prevent overlap between surface classes
    for (unsigned li : reg->lotBuckets[bIdx]) {
        const auto& l = reg->lots[li];
        if (!l.isPark) continue;
        const float parkPad = std::hypot(l.half.x, l.half.z) + 1.f;
        const int x0 = std::max(0, static_cast<int>(std::floor((l.center.x - parkPad - origin.x) / fineStep)));
        const int z0 = std::max(0, static_cast<int>(std::floor((l.center.z - parkPad - origin.z) / fineStep)));
        const int x1 = std::min(fineCells, static_cast<int>(std::ceil((l.center.x + parkPad - origin.x) / fineStep)));
        const int z1 = std::min(fineCells, static_cast<int>(std::ceil((l.center.z + parkPad - origin.z) / fineStep)));
        for (int z = z0; z <= z1; ++z) for (int x = x0; x <= x1; ++x) {
            const Vec3 wp = origin + Vec3{x * fineStep, 0, z * fineStep};
            if (signedDistOBB(wp, l.center, l.yaw, l.half) <= 0.f) {
                const float pathD = std::min(std::abs(wp.x - l.center.x) - 1.15f, std::abs(wp.z - l.center.z) - 1.15f);
                sidewalk[z][x] = std::min(sidewalk[z][x], pathD);
            }
        }
    }

    emitClippedField(chunk, asphalt, roadSurface, chunk.pavement, survey, {.52f, .56f, .58f});
    emitClippedField(chunk, gravel, roadSurface, chunk.gravel, survey, {.64f, .55f, .43f}, &asphalt);
    emitClippedField(chunk, sidewalk, roadSurface, chunk.sidewalk, survey, {.74f, .77f, .76f}, &asphalt, &gravel);

    // Emit junction-trimmed road markings (dashed yellow centerline + white edge lines + urban crosswalks)
    if (!survey) {
        unsigned markSlot = 3328;
        for (unsigned ei : reg->edgeBuckets[bIdx]) {
            const auto& e = reg->edges[ei];
            if (e.kind == RoadClass::CountryGravel || e.kind == RoadClass::Driveway) continue;
            const auto& na = reg->nodes[e.from];
            const auto& nb = reg->nodes[e.to];
            const Vec3 delta{nb.p.x - na.p.x, 0, nb.p.z - na.p.z};
            const float len = length(delta);
            if (len < 1.f) continue;
            const Vec3 dir = delta * (1.f / len);
            const Vec3 lat{dir.z, 0, -dir.x};
            const NodeMarkingTrim trimA = computeNodeMarkingTrim(*reg, e.from, e, dir);
            const NodeMarkingTrim trimB = computeNodeMarkingTrim(*reg, e.to, e, dir * -1.f);
            const float segLen = len - trimA.stripeTrim - trimB.stripeTrim;
            if (segLen < 2.5f) continue;

            // White edge stripes in chunk.sidewalk, cleanly broken across driveway mouths and junctions
            if (e.kind == RoadClass::Arterial || e.kind == RoadClass::UrbanStreet) {
                for (float side : {-1.f, 1.f}) {
                    std::vector<std::pair<float, float>> spans{{trimA.stripeTrim, len - trimB.stripeTrim}};
                    auto subtractGap = [&](float g0, float g1) {
                        if (g1 <= g0) return;
                        std::vector<std::pair<float, float>> next;
                        for (auto [s0, s1] : spans) {
                            if (g1 <= s0 || g0 >= s1) {
                                next.emplace_back(s0, s1);
                                continue;
                            }
                            if (g0 - s0 >= 0.5f) next.emplace_back(s0, g0);
                            if (s1 - g1 >= 0.5f) next.emplace_back(g1, s1);
                        }
                        spans = std::move(next);
                    };

                    for (unsigned dei : na.edges) {
                        const auto& d = reg->edges[dei];
                        if (d.kind != RoadClass::Driveway && d.kind != RoadClass::CountryGravel) continue;
                        const Vec3 ud = outwardUnitXZ(*reg, e.from, dei);
                        if ((ud.x * lat.x + ud.z * lat.z) * side > 0.2f) {
                            subtractGap(-1.f, d.halfWidth + 0.9f);
                        }
                    }
                    for (unsigned dei : nb.edges) {
                        const auto& d = reg->edges[dei];
                        if (d.kind != RoadClass::Driveway && d.kind != RoadClass::CountryGravel) continue;
                        const Vec3 ud = outwardUnitXZ(*reg, e.to, dei);
                        if ((ud.x * lat.x + ud.z * lat.z) * side > 0.2f) {
                            subtractGap(len - (d.halfWidth + 0.9f), len + 1.f);
                        }
                    }
                    for (unsigned dei : reg->edgeBuckets[bIdx]) {
                        const auto& d = reg->edges[dei];
                        if (d.kind != RoadClass::Driveway) continue;
                        if (d.from == e.from || d.from == e.to || d.to == e.from || d.to == e.to) continue;
                        for (unsigned dnid : {d.from, d.to}) {
                            const Vec3 dp = reg->nodes[dnid].p;
                            float t = 0.f;
                            const float distE = std::sqrt(distSqPointSegXZ(dp, na.p, nb.p, &t));
                            if (distE > e.halfWidth + 1.2f || t <= 0.f || t >= 1.f) continue;
                            const Vec3 ud = outwardUnitXZ(*reg, dnid, dei);
                            const float sHit = t * len;
                            if ((ud.x * lat.x + ud.z * lat.z) * side > 0.2f) {
                                subtractGap(sHit - (d.halfWidth + 0.9f), sHit + (d.halfWidth + 0.9f));
                            }
                        }
                    }

                    for (auto [s0, s1] : spans) {
                        if (s1 - s0 < 0.5f) continue;
                        const Vec3 mid = na.p + dir * (0.5f * (s0 + s1));
                        emitQuadOnGround(chunk, mid + lat * (side * (e.halfWidth - .18f)), dir, lat,
                                         0.5f * (s1 - s0), .045f, .031f, chunk.sidewalk);
                    }
                }

                // Urban crosswalk bars neatly perpendicular to street, outside curb returns
                if (e.kind == RoadClass::UrbanStreet) {
                    const float maxU = std::max(0.f, e.halfWidth - 0.45f - 0.22f);
                    const int nBars = std::max(2, static_cast<int>(std::floor((2.f * maxU) / 0.85f)) + 1);
                    auto emitCrosswalk = [&](float crossAt) {
                        const Vec3 cc = na.p + dir * crossAt;
                        for (int bi = 0; bi < nBars; ++bi) {
                            const float frac = nBars > 1 ? static_cast<float>(bi) / static_cast<float>(nBars - 1) : 0.5f;
                            const float u = std::lerp(-maxU, maxU, frac);
                            emitQuadOnGround(chunk, cc + lat * u, dir, lat, 0.72f, 0.22f, .032f, chunk.sidewalk);
                        }
                    };
                    if (trimA.hasCrosswalkAnchor) emitCrosswalk(trimA.junctionClear + 0.95f);
                    if (trimB.hasCrosswalkAnchor) emitCrosswalk(len - trimB.junctionClear - 0.95f);
                }
            }

            // Dashed yellow centerline using sloped Decor strips
            if (e.kind == RoadClass::Arterial && markSlot < 3516) {
                const float yaw = std::atan2(dir.x, dir.z);
                for (float s = trimA.stripeTrim + 2.0f; s + 0.75f <= len - trimB.stripeTrim && markSlot < 3516; s += 4.5f) {
                    const Vec3 p = na.p + dir * s;
                    if (chunkAt(p) != chunk.key) continue;
                    const float y0 = groundHeight(seed, p.x - dir.x * 0.72f, p.z - dir.z * 0.72f);
                    const float y1 = groundHeight(seed, p.x + dir.x * 0.72f, p.z + dir.z * 0.72f);
                    const float pitchAngle = -std::atan2(y1 - y0, 1.44f);
                    const Quat qh = yawRotation(yaw);
                    const float sp = std::sin(pitchAngle * 0.5f), cp = std::cos(pitchAngle * 0.5f);
                    const Quat qp{sp, 0, 0, cp};
                    const Quat combined{qh.w * qp.x + qh.x * qp.w + qh.y * qp.z - qh.z * qp.y,
                                        qh.w * qp.y - qh.x * qp.z + qh.y * qp.w + qh.z * qp.x,
                                        qh.w * qp.z + qh.x * qp.y - qh.y * qp.x + qh.z * qp.w,
                                        qh.w * qp.w - qh.x * qp.x - qh.y * qp.y - qh.z * qp.z};
                    chunk.entities.push_back({
                        makeId(seed, chunk.key, markSlot++), Role::Decor, Shape::Box, Material::Stone,
                        {{p.x, 0.5f * (y0 + y1) + .029f, p.z}, combined},
                        {.042f, .010f, .72f}, {1.4f, 1.14f, .54f}, 0.f
                    });
                }
            }
        }
    }
}

void generateChunkDetails(std::uint32_t seed, Chunk& chunk, std::vector<MapPatch>* survey, bool lodOnly, bool plans, bool living) {
    const auto [rx, rz] = regionOfChunk(chunk.key);
    const auto reg = getRegion(seed, rx, rz);
    const unsigned bIdx = bucketIndex(rx, rz, chunk.key);

    // The wider lot buckets serve coverage queries. Only the owner emits building entities.
    for (unsigned li : reg->ownedLotBuckets[bIdx]) {
        const auto& l = reg->lots[li];
        if (survey) {
            if (l.isPark) {
                survey->push_back({l.center, {l.half.x, 0, l.half.z}, {.24f, .44f, .24f}});
            } else {
                const Vec3 c = l.archetype == BuildingArchetype::ShopCafe ? Vec3{.45f, .72f, .86f} :
                               l.archetype == BuildingArchetype::ApartmentOffice ? Vec3{.72f, .64f, .56f} :
                               l.archetype == BuildingArchetype::WarehouseDepot || l.archetype == BuildingArchetype::WorkshopGarage ? Vec3{.78f, .55f, .38f} :
                               Vec3{.80f, .69f, .54f};
                const Vec3 u = rotate(yawRotation(l.yaw), {l.half.x, 0, 0});
                const Vec3 v = rotate(yawRotation(l.yaw), {0, 0, l.half.z});
                survey->push_back({l.center, {std::abs(u.x) + std::abs(v.x), 0, std::abs(u.z) + std::abs(v.z)}, c});
            }
            continue;
        }
        if (!l.isPark)emitBuilding(chunk,l,lodOnly,plans,living);
        if (l.isPark) {
            unsigned slot = 2560 + l.localSlotIdx * 64;
            const Quat pq = yawRotation(l.yaw);
            const auto addPark = [&](Role role, Shape shape, Material mat, Vec3 lp, Vec3 half, Vec3 tint, float yawOff = 0.f) {
                chunk.entities.push_back({makeId(seed, chunk.key, slot++), role, shape, mat,
                                          {l.center + rotate(pq, lp), yawRotation(l.yaw + yawOff)}, half, tint});
            };
            // Stepped fountain / plaza monument centerpiece
            addPark(Role::Static, Shape::Box, Material::Stone, {0.f, 0.16f, 0.f}, {2.05f, 0.16f, 2.05f}, {.76f, .78f, .80f});
            addPark(Role::Decor, Shape::Box, Material::Glass, {0.f, 0.30f, 0.f}, {1.62f, 0.05f, 1.62f}, {.38f, .64f, .80f});
            addPark(Role::Static, Shape::Cylinder, Material::Stone, {0.f, 0.72f, 0.f}, {0.42f, 0.55f, 0.42f}, {.74f, .78f, .82f});
            addPark(Role::Decor, Shape::Cylinder, Material::Stone, {0.f, 1.24f, 0.f}, {0.78f, 0.09f, 0.78f}, {.80f, .82f, .84f});
            addPark(Role::Decor, Shape::Cylinder, Material::Stone, {0.f, 1.50f, 0.f}, {0.18f, 0.24f, 0.18f}, {.76f, .79f, .83f});

            // Perimeter stone curbs leaving N/S/E/W cross-paths open
            const float px = std::max(3.5f, l.half.x - 0.35f);
            const float pz = std::max(3.5f, l.half.z - 0.35f);
            const float segX = std::max(0.6f, (px - 1.55f) * 0.5f);
            const float segZ = std::max(0.6f, (pz - 1.55f) * 0.5f);
            for (float sx : {-1.f, 1.f}) {
                for (float sz : {-1.f, 1.f}) {
                    addPark(Role::Static, Shape::Box, Material::Stone,
                            {sx * (1.55f + segX), 0.12f, sz * pz}, {segX, 0.12f, 0.14f}, {.72f, .74f, .76f});
                    addPark(Role::Static, Shape::Box, Material::Stone,
                            {sx * px, 0.12f, sz * (1.55f + segZ)}, {0.14f, 0.12f, segZ}, {.72f, .74f, .76f});
                }
            }

            if (!lodOnly) {
                // 4 inward-facing wooden benches around the plaza
                const float bx = std::min(3.4f, px - 1.4f), bz = std::min(3.4f, pz - 1.4f);
                for (float sx : {-1.f, 1.f}) {
                    for (float sz : {-1.f, 1.f}) {
                        const float bYaw = std::atan2(-sx, -sz);
                        const Vec3 bPos{sx * bx, 0.f, sz * bz};
                        addPark(Role::Static, Shape::Box, Material::Wood, bPos + Vec3{0, 0.36f, 0},
                                {0.82f, 0.07f, 0.28f}, {.78f, .62f, .44f}, bYaw);
                        const Vec3 backOff = rotate(yawRotation(bYaw), {0, 0.56f, -0.22f});
                        addPark(Role::Decor, Shape::Box, Material::Wood, bPos + backOff,
                                {0.82f, 0.14f, 0.05f}, {.72f, .56f, .39f}, bYaw);
                    }
                }
                // 4 corner ornamental planters
                if (px >= 5.2f && pz >= 5.2f) {
                    for (float sx : {-1.f, 1.f}) {
                        for (float sz : {-1.f, 1.f}) {
                            const Vec3 pl{sx * (px - 1.05f), 0.f, sz * (pz - 1.05f)};
                            addPark(Role::Static, Shape::Box, Material::Stone, pl + Vec3{0, 0.26f, 0},
                                    {0.62f, 0.26f, 0.62f}, {.70f, .71f, .73f});
                            addPark(Role::Decor, Shape::Box, Material::Foliage, pl + Vec3{0, 0.78f, 0},
                                    {0.55f, 0.42f, 0.55f}, {.24f, .52f, .28f});
                        }
                    }
                }
            }
        }
    }

    // Varied angular broadleaf & conifer trees clear of roads, lots, and starter/relay/ridge anchors
    const Vec3 origin{static_cast<float>(chunk.key.x) * chunkSize, 0, static_cast<float>(chunk.key.z) * chunkSize};
    unsigned treeSlot = 2816;
    for (unsigned i = 0; i < 12 && treeSlot + 12 < 2960; ++i) {
        const Rng tr{hash2(seed, netTreeStream ^ i, chunk.key.x, chunk.key.z)};
        const float lx = 2.5f + static_cast<float>(i % 4) * 7.8f + tr.range(0, -1.8f, 1.8f);
        const float lz = 2.5f + static_cast<float>(i / 4) * 9.5f + tr.range(1, -2.0f, 2.0f);
        const Vec3 wp{origin.x + lx, 0, origin.z + lz};
        if (rx == 0 && rz == 0 && inPreservedRegion00Anchor(wp.x, wp.z)) continue;
        bool blocked = false;
        for (unsigned ei : reg->edgeBuckets[bIdx]) {
            const auto& e = reg->edges[ei];
            const float d = std::sqrt(distSqPointSegXZ(wp, reg->nodes[e.from].p, reg->nodes[e.to].p));
            if (d < e.halfWidth + (e.sidewalk ? 3.4f : 2.3f)) { blocked = true; break; }
        }
        if (blocked) continue;
        for (unsigned li : reg->lotBuckets[bIdx]) {
            const auto& l = reg->lots[li];
            if (!l.isPark && distPointOBB(wp, l.center, l.yaw, l.half) < 2.2f) { blocked = true; break; }
            if (l.isPark && length(Vec3{wp.x - l.center.x, 0, wp.z - l.center.z}) < 3.2f) { blocked = true; break; }
        }
        if (blocked) continue;
        if (survey) {
            survey->push_back({{wp.x, 0, wp.z}, {1.1f, 0, 1.1f}, {.16f, .43f, .22f}});
            continue;
        }
        const float y = groundHeight(seed, wp.x, wp.z);
        const float h = tr.range(2, 4.8f, 8.8f);
        const float rad = tr.range(3, 0.19f, 0.34f);
        const bool conifer = tr.unit(4) > 0.58f;
        const Vec3 leafTint{tr.range(5, 0.74f, 1.12f), tr.range(6, 0.84f, 1.12f), tr.range(7, 0.62f, 1.04f)};
        chunk.entities.push_back({makeId(seed, chunk.key, treeSlot++), Role::Static, Shape::Cylinder, Material::Wood,
                                  {{wp.x, y + h * 0.32f - 0.12f, wp.z}}, {rad, h * 0.32f + 0.12f, rad}, {.57f, .46f, .37f}});
        if (conifer) {
            for (int layer = 0; layer < (lodOnly ? 2 : 3); ++layer) {
                const float fi = static_cast<float>(layer);
                const float r = h * (.23f - fi * .042f);
                chunk.entities.push_back({makeId(seed, chunk.key, treeSlot++), Role::Decor, Shape::Cone, Material::Foliage,
                                          {{wp.x, y + h * (.48f + .15f * fi), wp.z}},
                                          {r, h * (.29f - .02f * fi), r}, leafTint * (1.f + fi * .07f)});
            }
        } else {
            const int boughs = lodOnly ? 2 : 4;
            for (int b = 0; b < boughs; ++b) {
                const float ang = tr.range(8, 0.f, 2.f * pi) + static_cast<float>(b) * (2.f * pi / 3.f) + tr.range(10 + b, -0.3f, 0.3f);
                const float spread = b == 3 ? 0.f : h * tr.range(14 + b, 0.14f, 0.22f);
                const float fy = h * (b == 3 ? 0.88f : tr.range(18 + b, 0.62f, 0.78f));
                const Vec3 crownPos{wp.x + spread * std::cos(ang), y + fy, wp.z + spread * std::sin(ang)};
                if (!lodOnly && b < 3) {
                    const Vec3 start{wp.x, y + 0.42f * h, wp.z};
                    const Vec3 axis = crownPos - start;
                    const Vec3 dir = unit(axis);
                    const Vec3 c = unit(cross({0, 1, 0}, dir));
                    const float tilt = std::acos(std::clamp(dir.y, -1.f, 1.f));
                    const float s = std::sin(tilt * 0.5f);
                    const Quat bq{c.x * s, c.y * s, c.z * s, std::cos(tilt * 0.5f)};
                    chunk.entities.push_back({makeId(seed, chunk.key, treeSlot++), Role::Decor, Shape::Cylinder, Material::Wood,
                                              {(start + crownPos) * 0.5f, bq},
                                              {rad * 0.48f, length(axis) * 0.5f, rad * 0.48f}, {.59f, .49f, .40f}});
                }
                const float cr = h * tr.range(22 + b, 0.19f, 0.25f);
                chunk.entities.push_back({makeId(seed, chunk.key, treeSlot++), Role::Decor, Shape::Box, Material::Foliage,
                                          {crownPos, yawRotation(ang + 0.4f)},
                                          {cr * 1.15f, cr * 0.72f, cr * 0.96f}, leafTint * (1.f + b * 0.06f)});
            }
        }
    }

    // Cohesive urban streetlamps along sidewalked UrbanStreet edges + rural/industrial side-yard details
    if (!survey && !lodOnly) {
        unsigned streetSlot = 2960;
        for (unsigned ei : reg->edgeBuckets[bIdx]) {
            if (streetSlot + 2 >= 3196) break;
            const auto& e = reg->edges[ei];
            if (e.kind != RoadClass::UrbanStreet || !e.sidewalk) continue;
            const auto& na = reg->nodes[e.from];
            const auto& nb = reg->nodes[e.to];
            const float len = std::hypot(nb.p.x - na.p.x, nb.p.z - na.p.z);
            if (len < 10.f) continue;
            const Vec3 dir{(nb.p.x - na.p.x) / len, 0.f, (nb.p.z - na.p.z) / len};
            const Vec3 lat{dir.z, 0.f, -dir.x};
            const NodeMarkingTrim trimA = computeNodeMarkingTrim(*reg, e.from, e, dir);
            const NodeMarkingTrim trimB = computeNodeMarkingTrim(*reg, e.to, e, dir * -1.f);
            const float s0 = trimA.stripeTrim + 2.5f;
            const float s1 = len - trimB.stripeTrim - 2.5f;
            if (s1 - s0 < 2.f) continue;

            unsigned lampIdx = 0;
            for (float s = s0; s <= s1 && streetSlot + 2 < 3196; s += 14.f, ++lampIdx) {
                const float side = (lampIdx & 1u) ? 1.f : -1.f;
                const Vec3 lp = na.p + dir * s + lat * (side * (e.halfWidth + 1.62f));
                if (chunkAt(lp) != chunk.key) continue;
                if (rx == 0 && rz == 0 && inPreservedRegion00Anchor(lp.x, lp.z)) continue;

                bool clear = true;
                for (unsigned oei : reg->edgeBuckets[bIdx]) {
                    if (oei == ei) continue;
                    const auto& oe = reg->edges[oei];
                    const float d = std::sqrt(distSqPointSegXZ(lp, reg->nodes[oe.from].p, reg->nodes[oe.to].p));
                    const float req = (oe.kind == RoadClass::Driveway)
                                          ? (oe.halfWidth + 1.6f)
                                          : (oe.halfWidth + (oe.sidewalk ? 1.0f : 1.5f));
                    if (d < req) { clear = false; break; }
                }
                if (!clear) continue;
                for (unsigned li : reg->lotBuckets[bIdx]) {
                    const auto& l = reg->lots[li];
                    if (l.isPark) {
                        if (signedDistOBB(lp, l.center, l.yaw, l.half) < 0.8f) { clear = false; break; }
                    } else {
                        if (distPointOBB(lp, l.center, l.yaw, l.half) < 1.85f ||
                            std::hypot(lp.x - l.access.x, lp.z - l.access.z) < 2.4f) {
                            clear = false;
                            break;
                        }
                    }
                }
                if (!clear) continue;

                const float ly = groundHeight(seed, lp.x, lp.z);
                chunk.entities.push_back({makeId(seed, chunk.key, streetSlot++), Role::Static, Shape::Cylinder, Material::Metal,
                                          {{lp.x, ly + 1.65f, lp.z}}, {0.07f, 1.65f, 0.07f}, {.22f, .24f, .27f}});
                chunk.entities.push_back({makeId(seed, chunk.key, streetSlot++), Role::Decor, Shape::Box, Material::Glass,
                                          {{lp.x, ly + 3.36f, lp.z}}, {0.16f, 0.13f, 0.16f}, {1.32f, 1.15f, .76f}});
            }
        }

        for (unsigned li : reg->ownedLotBuckets[bIdx]) {
            if (streetSlot + 5 >= 3196) break;
            const auto& l = reg->lots[li];
            if (l.isPark) continue;
            const bool isFarm = (l.archetype == BuildingArchetype::FarmRoadside);
            const bool isInd = (l.archetype == BuildingArchetype::WorkshopGarage ||
                                l.archetype == BuildingArchetype::WarehouseDepot);
            if (!isFarm && !isInd) continue;

            unsigned sideIdx = static_cast<unsigned>((l.seed ^ li) & 1ULL);
            if (l.sideGroundY[sideIdx] > l.center.y + 0.25f) sideIdx ^= 1u;
            if (l.sideGroundY[sideIdx] > l.center.y + 0.25f) continue;

            const float sSign = (sideIdx == 0) ? -1.f : 1.f;
            const Quat lq = yawRotation(l.yaw);
            const Vec3 yp = l.center + rotate(lq, {sSign * (l.half.x + 2.15f), 0.f, 0.f});
            if (chunkAt(yp) != chunk.key) continue;
            if (rx == 0 && rz == 0 && inPreservedRegion00Anchor(yp.x, yp.z)) continue;
            if (std::hypot(yp.x - l.access.x, yp.z - l.access.z) < 2.6f) continue;

            bool clear = true;
            for (unsigned oei : reg->edgeBuckets[bIdx]) {
                const auto& oe = reg->edges[oei];
                const float d = std::sqrt(distSqPointSegXZ(yp, reg->nodes[oe.from].p, reg->nodes[oe.to].p));
                if (d < oe.halfWidth + (oe.sidewalk ? 3.1f : 2.2f)) { clear = false; break; }
            }
            if (!clear) continue;
            for (unsigned oli : reg->lotBuckets[bIdx]) {
                if (oli == li) continue;
                const auto& ol = reg->lots[oli];
                if (distPointOBB(yp, ol.center, ol.yaw, ol.half) < 2.2f) { clear = false; break; }
            }
            if (!clear) continue;

            const float yy = groundHeight(seed, yp.x, yp.z);
            if (std::abs(yy - l.center.y) > 0.40f) continue;

            if (isFarm) {
                const Vec3 pA = l.center + rotate(lq, {sSign * (l.half.x + 2.15f), 0.f, -1.6f});
                const Vec3 pB = l.center + rotate(lq, {sSign * (l.half.x + 2.15f), 0.f, +1.6f});
                const float yA = groundHeight(seed, pA.x, pA.z);
                const float yB = groundHeight(seed, pB.x, pB.z);
                if (std::abs(yA - l.center.y) > 0.45f || std::abs(yB - l.center.y) > 0.45f) continue;
                for (const Vec3 post : {Vec3{pA.x, yA + 0.48f, pA.z}, Vec3{pB.x, yB + 0.48f, pB.z}}) {
                    chunk.entities.push_back({makeId(seed, chunk.key, streetSlot++), Role::Static, Shape::Box, Material::Wood,
                                              {post, lq}, {0.07f, 0.48f, 0.07f}, {.60f, .46f, .33f}});
                }
                const float ym = 0.5f * (yA + yB);
                for (float ry : {0.42f, 0.78f}) {
                    chunk.entities.push_back({makeId(seed, chunk.key, streetSlot++), Role::Decor, Shape::Box, Material::Wood,
                                              {{yp.x, ym + ry, yp.z}, lq}, {0.04f, 0.05f, 1.65f}, {.64f, .50f, .36f}});
                }
            } else {
                chunk.entities.push_back({makeId(seed, chunk.key, streetSlot++), Role::Static, Shape::Box, Material::Wood,
                                          {{yp.x, yy + 0.32f, yp.z}, lq}, {0.56f, 0.32f, 0.44f}, {.72f, .56f, .38f}});
                chunk.entities.push_back({makeId(seed, chunk.key, streetSlot++), Role::Decor, Shape::Box, Material::Wood,
                                          {{yp.x, yy + 0.86f, yp.z}, yawRotation(l.yaw + 0.14f)}, {0.38f, 0.22f, 0.32f}, {.64f, .49f, .34f}});
                const Vec3 bp = l.center + rotate(lq, {sSign * (l.half.x + 2.0f), 0.f, -2.0f});
                const float yb = groundHeight(seed, bp.x, bp.z);
                if (std::abs(yb - l.center.y) <= 0.45f) {
                    chunk.entities.push_back({makeId(seed, chunk.key, streetSlot++), Role::Static, Shape::Cylinder, Material::Stone,
                                              {{bp.x, yb + 0.40f, bp.z}}, {0.16f, 0.40f, 0.16f}, {.70f, .72f, .74f}});
                }
            }
        }
    }
}

std::vector<SettlementInfo> settlementsInBounds(std::uint32_t seed, Vec3 min, Vec3 max) {
    std::vector<SettlementInfo> out;
    const auto [rx0, rz0] = regionOfPoint(min.x, min.z);
    const auto [rx1, rz1] = regionOfPoint(max.x, max.z);
    for (int rz = rz0; rz <= rz1; ++rz) {
        for (int rx = rx0; rx <= rx1; ++rx) {
            const auto reg = getRegion(seed, rx, rz);
            for (const auto& s : reg->settlements) {
                if (s.center.x + s.radius >= min.x && s.center.x - s.radius <= max.x &&
                    s.center.z + s.radius >= min.z && s.center.z - s.radius <= max.z) {
                    out.push_back(s);
                }
            }
        }
    }
    return out;
}

std::vector<NetworkPoiInfo> poisNear(std::uint32_t seed, Vec3 focus) {
    const auto [rx, rz] = regionOfPoint(focus.x, focus.z);
    return getRegion(seed, rx, rz)->pois;
}

} // namespace cg::net
