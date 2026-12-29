#include <cmath>
#include <cassert>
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
struct EdgeAxisWedge : Manifold {

	struct EdgeAxis
	{
		b3Vec3 normal;
		float separation;
		int edgeA;
		int edgeB;
	};

	// Gauss map arc of one edge in frame A, with the peak of dot(n, d) on its great circle
	struct Arc
	{
		b3Vec3 u;
		b3Vec3 v;
		b3Vec3 peak;
		float a;
		float b;
		float c;
		float separationU;
		float separationV;

		// Angle from the peak to the nearest end of the arc, negative when the peak is on the arc
		float outsideDegrees;
		bool inside;
	};

	enum HullType
	{
		e_slab = 0,
		e_tetrahedron,
		e_complex,
	};
explicit EdgeAxisWedge( SampleContext* context )
		: Manifold( context )
	{
		

		m_transformA = { { 0.0f, 0.0f, 0.0f }, b3Quat_identity };
		m_transformB = { { 0.0f, 3.6f, 0.0f }, b3Quat_identity };

		m_gaussCenter = { -10.0f, 1.0f, 0.0f };
		m_gaussRadius = 2.0f;
		m_searchCount = 0;
		m_searchFound = false;
		m_hullType = e_slab;
		m_createdHull = nullptr;

		// Start with an example
		SetHull( m_hullType );
	}
~EdgeAxisWedge()
	{
		if ( m_createdHull != nullptr )
		{
			b3DestroyHull( m_createdHull );
		}
	}
void SetHull( int type )
	{
		if ( m_createdHull != nullptr )
		{
			b3DestroyHull( m_createdHull );
			m_createdHull = nullptr;
		}

		if ( type == e_slab )
		{
			m_box = b3MakeBoxHull( 2.0f, 0.25f, 1.0f );
			m_hullA = &m_box.base;
		}
		else if ( type == e_tetrahedron )
		{
			b3Vec3 points[4] = { { 1.0f, 1.0f, 1.0f }, { 1.0f, -1.0f, -1.0f }, { -1.0f, 1.0f, -1.0f }, { -1.0f, -1.0f, 1.0f } };
			m_createdHull = b3CreateHull( points, 4, 4 );
			m_hullA = m_createdHull;
		}
		else
		{
			m_createdHull = b3CreateComplexHull( 2.0f );
			m_hullA = m_createdHull;
		}

		m_hullB = m_hullA;
		m_hullType = type;
		m_seed = 12345;
		Search();
	}
float RandomFloat()
	{
		m_seed = m_seed * 1664525u + 1013904223u;
		return (float)( m_seed >> 8 ) / 16777216.0f;
	}
b3Vec3 RandomDirection()
	{
		b3Vec3 v;
		float lengthSquared;
		do
		{
			v = { 2.0f * RandomFloat() - 1.0f, 2.0f * RandomFloat() - 1.0f, 2.0f * RandomFloat() - 1.0f };
			lengthSquared = b3Dot( v, v );
		}
		while ( lengthSquared > 1.0f || lengthSquared < 0.01f );

		return b3Normalize( v );
	}
static EdgeAxis FindBestEdgeAxis( const b3HullData* hullA, const b3HullData* hullB, b3Transform transformBtoA )
	{
		const b3HullHalfEdge* edgesA = b3GetHullEdges( hullA );
		const b3Plane* planesA = b3GetHullPlanes( hullA );
		const b3Vec3* pointsA = b3GetHullPoints( hullA );
		const b3HullHalfEdge* edgesB = b3GetHullEdges( hullB );
		const b3Plane* planesB = b3GetHullPlanes( hullB );
		const b3Vec3* pointsB = b3GetHullPoints( hullB );

		const float eps = -0.0001f;
		float squaredTolerance = B3_PARALLEL_EDGE_TOL * B3_PARALLEL_EDGE_TOL;

		EdgeAxis best = { b3Vec3_zero, -FLT_MAX, B3_NULL_INDEX, B3_NULL_INDEX };

		for ( int j = 0; j < hullB->edgeCount; j += 2 )
		{
			// B face normals and vertices in frame A, negated
			b3Vec3 C = b3Neg( b3RotateVector( transformBtoA.q, planesB[edgesB[j].face].normal ) );
			b3Vec3 D = b3Neg( b3RotateVector( transformBtoA.q, planesB[edgesB[j + 1].face].normal ) );
			b3Vec3 bv0 = b3Neg( b3TransformPoint( transformBtoA, pointsB[edgesB[j].origin] ) );
			b3Vec3 bv1 = b3Neg( b3TransformPoint( transformBtoA, pointsB[edgesB[j + 1].origin] ) );
			b3Vec3 DC = b3Sub( bv1, bv0 );

			for ( int i = 0; i < hullA->edgeCount; i += 2 )
			{
				b3Vec3 n0 = planesA[edgesA[i].face].normal;
				b3Vec3 n1 = planesA[edgesA[i + 1].face].normal;
				b3Vec3 av0 = pointsA[edgesA[i].origin];
				b3Vec3 edge = b3Sub( pointsA[edgesA[i + 1].origin], av0 );

				float CBA = b3Dot( C, edge );
				float DBA = b3Dot( D, edge );
				float ADC = b3Dot( n0, DC );
				float BDC = b3Dot( n1, DC );
				if ( CBA * DBA >= eps || ADC * BDC >= eps || CBA * BDC >= eps )
				{
					continue;
				}

				if ( b3MaxFloat( CBA * CBA, DBA * DBA ) <= squaredTolerance * b3Dot( edge, edge ) )
				{
					continue;
				}

				float t = -CBA / ( DBA - CBA );
				b3Vec3 normal = b3Normalize( b3MulAdd( C, t, b3Sub( D, C ) ) );
				float separation = -b3Dot( normal, b3Add( av0, bv0 ) );
				if ( separation > best.separation )
				{
					best = { normal, separation, i, j };
				}
			}
		}

		return best;
	}
static Arc MakeArc( b3Vec3 u, b3Vec3 v, b3Vec3 d, float separationU, float separationV )
	{
		Arc arc;
		arc.u = u;
		arc.v = v;
		arc.a = b3Dot( u, d );
		arc.b = b3Dot( v, d );
		arc.c = b3Dot( u, v );
		arc.inside = arc.a >= arc.c * arc.b && arc.b >= arc.c * arc.a;
		arc.separationU = separationU;
		arc.separationV = separationV;

		b3Vec3 axis = b3Normalize( b3Cross( u, v ) );
		b3Vec3 inPlane = b3MulSub( d, b3Dot( d, axis ), axis );
		arc.peak = b3LengthSquared( inPlane ) > 1.0e-12f ? b3Normalize( inPlane ) : u;

		float arcAngle = acosf( b3ClampFloat( arc.c, -1.0f, 1.0f ) );
		float angleU = acosf( b3ClampFloat( b3Dot( u, arc.peak ), -1.0f, 1.0f ) );
		float angleV = acosf( b3ClampFloat( b3Dot( v, arc.peak ), -1.0f, 1.0f ) );
		float nearest = b3MinFloat( angleU, angleV ) * 180.0f / B3_PI;
		arc.outsideDegrees = ( angleU <= arcAngle && angleV <= arcAngle ) ? -nearest : nearest;
		return arc;
	}
float MaxSeparation( b3Transform transformBtoA, float* faceSeparationA, float* faceSeparationB, EdgeAxis* edgeAxis ) const
	{
		float separationA = -FLT_MAX;
		for ( int i = 0; i < m_hullA->faceCount; ++i )
		{
			separationA = b3MaxFloat( separationA, HullCulling::FaceSeparationA( m_hullA, m_hullB, transformBtoA, i ) );
		}

		float separationB = -FLT_MAX;
		for ( int i = 0; i < m_hullB->faceCount; ++i )
		{
			separationB = b3MaxFloat( separationB, HullCulling::FaceSeparationB( m_hullA, m_hullB, transformBtoA, i ) );
		}

		EdgeAxis edge = FindBestEdgeAxis( m_hullA, m_hullB, transformBtoA );

		if ( faceSeparationA != nullptr )
		{
			*faceSeparationA = separationA;
			*faceSeparationB = separationB;
			*edgeAxis = edge;
		}

		return b3MaxFloat( edge.separation, b3MaxFloat( separationA, separationB ) );
	}
void Search()
	{
		m_searchFound = false;
		m_searchCount = 0;

		for ( int trial = 0; trial < 500 && m_searchFound == false; ++trial )
		{
			m_searchCount += 1;

			b3Vec3 direction = RandomDirection();
			b3Vec3 axis = RandomDirection();
			float angle = 2.0f * B3_PI * RandomFloat();
			b3Quat rotation = b3MakeQuatFromAxisAngle( axis, angle );

			// Bisect on the center distance to reach a slight overlap
			float target = -0.02f * b3GetLengthUnitsPerMeter();
			float lower = 0.0f;
			float upper = 1.1f * ( b3Length( b3AABB_Extents( m_hullA->aabb ) ) + b3Length( b3AABB_Extents( m_hullB->aabb ) ) );
			for ( int iteration = 0; iteration < 24; ++iteration )
			{
				float mid = 0.5f * ( lower + upper );
				b3Transform transform = { b3MulSV( mid, direction ), rotation };
				if ( MaxSeparation( transform, nullptr, nullptr, nullptr ) < target )
				{
					lower = mid;
				}
				else
				{
					upper = mid;
				}
			}

			m_transformB = { m_transformA.p + b3MulSV( upper, direction ), rotation };
			Compute();

			// Only accept clear examples, well outside the wedge with a clear edge win
			float margin = m_edge.separation - b3MaxFloat( m_faceSeparationA, m_faceSeparationB );
			float outside = b3MaxFloat( m_arcA.outsideDegrees, m_arcB.outsideDegrees );
			m_searchFound = m_edgeWins && outside >= 10.0f && margin >= 0.02f * b3GetLengthUnitsPerMeter();
		}
	}
void Compute()
	{
		b3Transform transformBtoA = b3InvMulWorldTransforms( m_transformA, m_transformB );
		MaxSeparation( transformBtoA, &m_faceSeparationA, &m_faceSeparationB, &m_edge );
		m_edgeWins = m_edge.edgeA != B3_NULL_INDEX && m_edge.separation > b3MaxFloat( m_faceSeparationA, m_faceSeparationB );

		m_centerOffset = b3Sub( b3TransformPoint( transformBtoA, m_hullB->center ), m_hullA->center );
		m_radius = m_hullA->innerRadius + m_hullB->innerRadius;

		if ( m_edge.edgeA == B3_NULL_INDEX )
		{
			return;
		}

		const b3HullHalfEdge* edgesA = b3GetHullEdges( m_hullA );
		const b3Plane* planesA = b3GetHullPlanes( m_hullA );
		int faceA1 = edgesA[m_edge.edgeA].face;
		int faceA2 = edgesA[m_edge.edgeA + 1].face;
		m_arcA = MakeArc( planesA[faceA1].normal, planesA[faceA2].normal, m_centerOffset,
						  HullCulling::FaceSeparationA( m_hullA, m_hullB, transformBtoA, faceA1 ),
						  HullCulling::FaceSeparationA( m_hullA, m_hullB, transformBtoA, faceA2 ) );

		const b3HullHalfEdge* edgesB = b3GetHullEdges( m_hullB );
		const b3Plane* planesB = b3GetHullPlanes( m_hullB );
		int faceB1 = edgesB[m_edge.edgeB].face;
		int faceB2 = edgesB[m_edge.edgeB + 1].face;
		b3Vec3 C = b3Neg( b3RotateVector( transformBtoA.q, planesB[faceB1].normal ) );
		b3Vec3 D = b3Neg( b3RotateVector( transformBtoA.q, planesB[faceB2].normal ) );
		m_arcB = MakeArc( C, D, m_centerOffset, HullCulling::FaceSeparationB( m_hullA, m_hullB, transformBtoA, faceB1 ),
						  HullCulling::FaceSeparationB( m_hullA, m_hullB, transformBtoA, faceB2 ) );
	}

	b3HullData* m_hullA;
	b3HullData* m_hullB;
	EdgeAxis m_edge;
	Arc m_arcA;
	Arc m_arcB;
	b3Vec3 m_centerOffset;
	b3Pos m_gaussCenter;
	float m_gaussRadius;
	float m_radius;
	float m_faceSeparationA;
	float m_faceSeparationB;
	uint32_t m_seed;
	int m_searchCount;
	bool m_searchFound;
	bool m_edgeWins;
	b3BoxHull m_box;
	b3HullData* m_createdHull;
	int m_hullType;

};
static void I(int x){fwrite(&x,4,1,stdout);}static void F(float x){fwrite(&x,4,1,stdout);}static void V(b3Vec3 v){F(v.x);F(v.y);F(v.z);}
static void Arc(const EdgeAxisWedge::Arc&a){V(a.u);V(a.v);V(a.peak);F(a.a);F(a.b);F(a.c);F(a.separationU);F(a.separationV);F(a.outsideDegrees);I(a.inside);}
static void Emit(EdgeAxisWedge&s,int kind,int phase,int index){I(kind);I(phase);I(index);I(s.m_searchCount);I(s.m_searchFound);I(s.m_edgeWins);I(s.m_seed);V(b3ToVec3(s.m_transformB.p));V(s.m_transformB.q.v);F(s.m_transformB.q.s);F(s.m_faceSeparationA);F(s.m_faceSeparationB);V(s.m_edge.normal);F(s.m_edge.separation);I(s.m_edge.edgeA);I(s.m_edge.edgeB);V(s.m_centerOffset);F(s.m_radius);if(s.m_edge.edgeA!=-1){Arc(s.m_arcA);Arc(s.m_arcB);}}
int main(){SampleContext ctx;g_randomSeed=615432;for(int kind=0;kind<3;kind++){EdgeAxisWedge s(&ctx);if(kind)s.SetHull(kind);for(int i=0;i<3;i++){if(i)s.Search();Emit(s,kind,0,i);}for(int i=0;i<64;i++){s.m_transformB.p=b3ToPos(RandomVec3Uniform(-4,4));s.m_transformB.q=RandomQuat();s.Compute();Emit(s,kind,1,i);}}return 0;}
