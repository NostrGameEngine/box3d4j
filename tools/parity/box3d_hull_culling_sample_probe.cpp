// Current native HullCulling compute methods with rendering omitted.
#include "box3d/box3d.h"
#include "box3d/constants.h"
#include "utils.h"
#include <cfloat>
#include <cstring>
#include <cstdio>
struct SampleContext {bool restart=false;};
struct Manifold {SampleContext*m_context;b3WorldTransform m_transformA,m_transformB;Manifold(SampleContext*c):m_context(c){} };
struct HullCulling : Manifold {

	enum FeatureState
	{
		e_unreached = 0,
		e_culled,
		e_tested,
	};

	enum EdgeBound
	{
		e_noBound = 0,
		e_sphereBound,
		e_supportBound,
		e_bothBounds,
	};

	// Mirrors B3_EDGE_PROBE_MIN_TESTS
	static constexpr int probeMinTests = 10;

	explicit HullCulling( SampleContext* context )
		: Manifold( context )
	{
		

		m_useCylinders = false;
		m_cylinderHeight = 2.0f;
		m_cylinderRadius = 2.0f;
		m_cylinderSides = 32;
		m_hullA = nullptr;
		m_hullB = nullptr;
		CreateHulls();

		m_transformA = { { 0.0f, 0.0f, 0.0f }, b3Quat_identity };
		m_transformB = { { 0.4f, 3.6f, 0.2f }, b3MakeQuatFromAxisAngle( b3Normalize( { 1.0f, 0.0f, 1.0f } ), 0.3f ) };

		m_showSpheres = true;
		m_showCulled = true;
		m_showNormals = true;
		m_edgeBound = e_bothBounds;
		ResetCounts();
	}
~HullCulling()
	{
		b3DestroyHull( m_hullA );
		b3DestroyHull( m_hullB );
	}
void CreateHulls()
	{
		if ( m_hullA != nullptr )
		{
			b3DestroyHull( m_hullA );
			b3DestroyHull( m_hullB );
		}

		if ( m_useCylinders )
		{
			float yOffset = -0.5f * m_cylinderHeight;
			m_hullA = b3CreateCylinder( m_cylinderHeight, m_cylinderRadius, yOffset, m_cylinderSides );
			m_hullB = b3CreateCylinder( m_cylinderHeight, m_cylinderRadius, yOffset, m_cylinderSides );
		}
		else
		{
			m_hullA = b3CreateComplexHull( 2.0f );
			m_hullB = b3CreateComplexHull( 2.0f );
		}
	}
void ResetCounts()
	{
		memset( m_faceStateA, 0, sizeof( m_faceStateA ) );
		memset( m_faceStateB, 0, sizeof( m_faceStateB ) );
		memset( m_edgeStateA, 0, sizeof( m_edgeStateA ) );
		memset( m_edgeStateB, 0, sizeof( m_edgeStateB ) );
		m_seedA = 0;
		m_seedB = 0;
		m_probeVertexA = 0;
		m_probeVertexB = 0;
		m_keptEdgeCountA = 0;
		m_keptEdgeCountB = 0;
		m_sphereKeptEdgeCountA = 0;
		m_sphereKeptEdgeCountB = 0;
		m_separationA = -FLT_MAX;
		m_separationB = -FLT_MAX;
		m_gap = 0.0f;
		m_probeApplied = false;
		m_separatedFeature = b3_invalidAxis;
	}
static float FaceSeparationA( const b3HullData* hullA, const b3HullData* hullB, b3Transform transformBtoA, int faceIndex,
								  int* vertexIndex = nullptr )
	{
		b3Plane plane = b3GetHullPlanes( hullA )[faceIndex];
		const b3Vec3* points = b3GetHullPoints( hullB );
		float separation = FLT_MAX;
		int bestIndex = 0;
		for ( int i = 0; i < hullB->vertexCount; ++i )
		{
			b3Vec3 point = b3TransformPoint( transformBtoA, points[i] );
			float s = b3Dot( plane.normal, point ) - plane.offset;
			if ( s < separation )
			{
				separation = s;
				bestIndex = i;
			}
		}

		if ( vertexIndex != nullptr )
		{
			*vertexIndex = bestIndex;
		}

		return separation;
	}
static float FaceSeparationB( const b3HullData* hullA, const b3HullData* hullB, b3Transform transformBtoA, int faceIndex,
								  int* vertexIndex = nullptr )
	{
		b3Plane plane = b3GetHullPlanes( hullB )[faceIndex];
		const b3Vec3* points = b3GetHullPoints( hullA );
		float separation = FLT_MAX;
		int bestIndex = 0;
		for ( int i = 0; i < hullA->vertexCount; ++i )
		{
			b3Vec3 point = b3InvTransformPoint( transformBtoA, points[i] );
			float s = b3Dot( plane.normal, point ) - plane.offset;
			if ( s < separation )
			{
				separation = s;
				bestIndex = i;
			}
		}

		if ( vertexIndex != nullptr )
		{
			*vertexIndex = bestIndex;
		}

		return separation;
	}
static bool ArcCanReachSorted( float a, float b, float c, float bound )
	{
		const float parallelTolerance = 1.0e-4f;
		float hi = b3MaxFloat( a, b );
		float lo = b3MinFloat( a, b );
		float u = lo - c * hi;
		float s = 1.0f - c * c;
		bool exterior = hi >= bound;
		bool interior = u >= 0.0f && ( u * u >= ( bound - hi ) * ( bound + hi ) * s || s < parallelTolerance );
		return exterior || interior;
	}
static int CullEdges( const b3HullData* hull, b3Vec3 point, float bound, uint8_t* states )
	{
		const b3HullHalfEdge* edges = b3GetHullEdges( hull );
		const b3Plane* planes = b3GetHullPlanes( hull );
		const float* cosines = b3GetHullEdgeCosines( hull );
		int keptCount = 0;
		for ( int i = 0; i < hull->edgeCount; i += 2 )
		{
			if ( states[i / 2] == e_culled )
			{
				continue;
			}

			b3Plane plane1 = planes[edges[i].face];
			b3Plane plane2 = planes[edges[i + 1].face];
			float d1 = b3Dot( plane1.normal, point ) - plane1.offset;
			float d2 = b3Dot( plane2.normal, point ) - plane2.offset;
			bool kept = ArcCanReachSorted( d1, d2, cosines[i >> 1], bound );
			states[i / 2] = kept ? e_tested : e_culled;
			keptCount += kept ? 1 : 0;
		}
		return keptCount;
	}
void ComputeCulling( b3Transform transformBtoA )
	{
		ResetCounts();

		const b3HullData* hullA = m_hullA;
		const b3HullData* hullB = m_hullB;
		const b3Plane* planesA = b3GetHullPlanes( hullA );
		const b3Plane* planesB = b3GetHullPlanes( hullB );
		float speculativeDistance = B3_SPECULATIVE_DISTANCE;

		b3Vec3 deltaCenter = b3Sub( b3TransformPoint( transformBtoA, hullB->center ), hullA->center );
		float centerDistance = b3Length( deltaCenter );
		float radius = hullA->innerRadius + hullB->innerRadius;
		float radiusBound = radius - ( B3_LINEAR_SLOP + 0.001f * ( centerDistance + radius ) );
		m_gap = centerDistance - radius;

		float dotA[B3_MAX_HULL_FACES];
		for ( int i = 0; i < hullA->faceCount; ++i )
		{
			dotA[i] = b3Dot( planesA[i].normal, deltaCenter );
			m_seedA = dotA[i] > dotA[m_seedA] ? i : m_seedA;
		}

		// The seed support vertex stands in for the probe if no face improves on it
		float seedSeparationA = FaceSeparationA( hullA, hullB, transformBtoA, m_seedA, &m_probeVertexB );
		float floorA = b3MinFloat( seedSeparationA, speculativeDistance );
		for ( int i = 0; i < hullA->faceCount; ++i )
		{
			if ( dotA[i] - radiusBound < b3MaxFloat( floorA, m_separationA ) )
			{
				m_faceStateA[i] = e_culled;
				continue;
			}

			m_faceStateA[i] = e_tested;
			int vertexIndex;
			float separation = FaceSeparationA( hullA, hullB, transformBtoA, i, &vertexIndex );
			if ( separation > m_separationA )
			{
				m_separationA = separation;
				m_probeVertexB = vertexIndex;
				if ( separation > speculativeDistance )
				{
					m_separatedFeature = b3_faceAxisA;
					return;
				}
			}
		}

		b3Vec3 deltaCenterB = b3Neg( b3InvRotateVector( transformBtoA.q, deltaCenter ) );
		float dotB[B3_MAX_HULL_FACES];
		for ( int i = 0; i < hullB->faceCount; ++i )
		{
			dotB[i] = b3Dot( planesB[i].normal, deltaCenterB );
			m_seedB = dotB[i] > dotB[m_seedB] ? i : m_seedB;
		}

		float seedSeparationB = FaceSeparationB( hullA, hullB, transformBtoA, m_seedB, &m_probeVertexA );
		float floorB = b3MaxFloat( seedSeparationB, m_separationA );
		floorB = b3MinFloat( floorB, speculativeDistance );
		for ( int i = 0; i < hullB->faceCount; ++i )
		{
			if ( dotB[i] - radiusBound < b3MaxFloat( floorB, m_separationB ) )
			{
				m_faceStateB[i] = e_culled;
				continue;
			}

			m_faceStateB[i] = e_tested;
			int vertexIndex;
			float separation = FaceSeparationB( hullA, hullB, transformBtoA, i, &vertexIndex );
			if ( separation > m_separationB )
			{
				m_separationB = separation;
				m_probeVertexA = vertexIndex;
				if ( separation > speculativeDistance )
				{
					m_separatedFeature = b3_faceAxisB;
					return;
				}
			}
		}

		bool useSphere = m_edgeBound == e_sphereBound || m_edgeBound == e_bothBounds;
		bool useSupport = m_edgeBound == e_supportBound || m_edgeBound == e_bothBounds;
		float maxFaceSeparation = b3MaxFloat( m_separationA, m_separationB );

		if ( useSphere )
		{
			// Inscribed sphere bound, the arc inputs are plane separations of the other hull's center
			float boundSlack = radius - radiusBound;
			float thresholdA = maxFaceSeparation + hullB->innerRadius - boundSlack;
			float thresholdB = maxFaceSeparation + hullA->innerRadius - boundSlack;
			b3Vec3 centerBinA = b3TransformPoint( transformBtoA, hullB->center );
			b3Vec3 centerAinB = b3InvTransformPoint( transformBtoA, hullA->center );
			m_keptEdgeCountA = CullEdges( hullA, centerBinA, thresholdA, m_edgeStateA );
			m_keptEdgeCountB = CullEdges( hullB, centerAinB, thresholdB, m_edgeStateB );
		}
		else
		{
			m_keptEdgeCountA = hullA->edgeCount / 2;
			m_keptEdgeCountB = hullB->edgeCount / 2;
			memset( m_edgeStateA, e_tested, m_keptEdgeCountA );
			memset( m_edgeStateB, e_tested, m_keptEdgeCountB );
		}

		m_sphereKeptEdgeCountA = m_keptEdgeCountA;
		m_sphereKeptEdgeCountB = m_keptEdgeCountB;

		// The probe is gated on the edge pair work in SIMD groups of A edges
		int testCount = m_keptEdgeCountB * ( ( m_keptEdgeCountA + 3 ) >> 2 );
		m_probeApplied = useSupport && testCount >= probeMinTests;
		if ( m_probeApplied )
		{
			float probeBound = maxFaceSeparation - ( 0.1f * B3_LINEAR_SLOP + 0.001f * b3AbsFloat( centerDistance + radius ) );
			b3Vec3 probeB = b3TransformPoint( transformBtoA, b3GetHullPoints( hullB )[m_probeVertexB] );
			b3Vec3 probeA = b3InvTransformPoint( transformBtoA, b3GetHullPoints( hullA )[m_probeVertexA] );
			m_keptEdgeCountA = CullEdges( hullA, probeB, probeBound, m_edgeStateA );
			m_keptEdgeCountB = CullEdges( hullB, probeA, probeBound, m_edgeStateB );
		}
	}

	b3HullData* m_hullA;
	b3HullData* m_hullB;
	uint8_t m_faceStateA[B3_MAX_HULL_FACES];
	uint8_t m_faceStateB[B3_MAX_HULL_FACES];
	uint8_t m_edgeStateA[B3_MAX_HULL_EDGES];
	uint8_t m_edgeStateB[B3_MAX_HULL_EDGES];
	int m_seedA;
	int m_seedB;

	// Support vertex on each hull for the best face of the other, it probes the edges of the other hull
	int m_probeVertexA;
	int m_probeVertexB;

	int m_keptEdgeCountA;
	int m_keptEdgeCountB;
	int m_sphereKeptEdgeCountA;
	int m_sphereKeptEdgeCountB;
	float m_separationA;
	float m_separationB;
	float m_gap;
	b3SeparatingFeature m_separatedFeature;
	float m_cylinderHeight;
	float m_cylinderRadius;
	int m_cylinderSides;
	bool m_useCylinders;
	bool m_showSpheres;
	bool m_showCulled;
	bool m_showNormals;
	int m_edgeBound;
	bool m_probeApplied;

};
static void I(int x){fwrite(&x,4,1,stdout);}static void F(float x){fwrite(&x,4,1,stdout);}
int main(){SampleContext ctx;g_randomSeed=3274567;for(int kind=0;kind<3;kind++){HullCulling s(&ctx);if(kind){s.m_useCylinders=true;s.m_cylinderSides=kind==1?3:32;s.CreateHulls();}for(int pose=0;pose<64;pose++){b3Transform t;if(pose==0)t={b3ToVec3(s.m_transformB.p),s.m_transformB.q};else{t.p=RandomVec3Uniform(-4,4);t.q=RandomQuat();}for(int mode=0;mode<4;mode++){s.m_edgeBound=mode;s.ComputeCulling(t);I(kind);I(pose);I(mode);fwrite(&t,28,1,stdout);I(s.m_seedA);I(s.m_seedB);I(s.m_probeVertexA);I(s.m_probeVertexB);I(s.m_keptEdgeCountA);I(s.m_keptEdgeCountB);I(s.m_sphereKeptEdgeCountA);I(s.m_sphereKeptEdgeCountB);I(s.m_separatedFeature);I(s.m_probeApplied);F(s.m_separationA);F(s.m_separationB);F(s.m_gap);I(s.m_hullA->faceCount);I(s.m_hullB->faceCount);I(s.m_hullA->edgeCount/2);I(s.m_hullB->edgeCount/2);for(int i=0;i<s.m_hullA->faceCount;i++)I(s.m_faceStateA[i]);for(int i=0;i<s.m_hullB->faceCount;i++)I(s.m_faceStateB[i]);for(int i=0;i<s.m_hullA->edgeCount/2;i++)I(s.m_edgeStateA[i]);for(int i=0;i<s.m_hullB->edgeCount/2;i++)I(s.m_edgeStateB[i]);}}}return 0;}
