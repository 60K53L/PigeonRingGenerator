using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Text;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Text;
using System.Xml;

using System.Windows.Forms;


public class PigeonRingGenerator
{
    // ==========================================
    // 1. EARCUT TRIANGULATION
    // ==========================================
    public class Earcut
    {
        public class Node
        {
            public int i;
            public double x, y;
            public Node prev, next;
            public bool steiner;
            public Node(int index, double x, double y)
            {
                this.i = index;
                this.x = x;
                this.y = y;
            }
        }

        private static List<Node> splitStack = new List<Node>();
        private static bool filteredOut = false;

        public static List<int> Triangulate(List<double> data, List<int> holeIndices, int dim = 2)
        {
            splitStack.Clear();
            filteredOut = false;

            bool hasHoles = holeIndices != null && holeIndices.Count > 0;
            int outerLen = hasHoles ? holeIndices[0] * dim : data.Count;

            Node outerNode = LinkedList(data, 0, outerLen, dim, true);
            List<int> triangles = new List<int>();

            if (outerNode == null || outerNode.next == outerNode.prev) return triangles;

            if (hasHoles) outerNode = EliminateHoles(data, holeIndices, outerNode, dim);

            EarcutLinked(outerNode, triangles);
            while (splitStack.Count > 0)
            {
                Node n = splitStack[splitStack.Count - 1];
                splitStack.RemoveAt(splitStack.Count - 1);
                EarcutLinked(n, triangles);
            }

            return triangles;
        }

        private static Node LinkedList(List<double> data, int start, int end, int dim, bool clockwise)
        {
            Node last = null;
            if (clockwise == (SignedArea(data, start, end, dim) > 0))
            {
                for (int i = start; i < end; i += dim)
                    last = InsertNode(i / dim, data[i], data[i + 1], last);
            }
            else
            {
                for (int i = end - dim; i >= start; i -= dim)
                    last = InsertNode(i / dim, data[i], data[i + 1], last);
            }
            if (last != null && Equals(last, last.next))
            {
                RemoveNode(last);
                last = last.next;
            }
            return last;
        }

        private static double SignedArea(List<double> data, int start, int end, int dim)
        {
            double sum = 0;
            for (int i = start, j = end - dim; i < end; i += dim)
            {
                sum += (data[j] - data[i]) * (data[i + 1] + data[j + 1]);
                j = i;
            }
            return sum;
        }

        private static Node InsertNode(int i, double x, double y, Node last)
        {
            Node p = new Node(i, x, y);
            if (last == null)
            {
                p.prev = p;
                p.next = p;
            }
            else
            {
                p.next = last.next;
                p.prev = last;
                last.next.prev = p;
                last.next = p;
            }
            return p;
        }

        private static void RemoveNode(Node p)
        {
            p.prev.next = p.next;
            p.next.prev = p.prev;
        }

        private static bool Equals(Node p1, Node p2)
        {
            return Math.Abs(p1.x - p2.x) < 1e-9 && Math.Abs(p1.y - p2.y) < 1e-9;
        }

        private static Node FilterPoints(Node start, Node end = null)
        {
            if (start == null) return start;
            if (end == null) end = start;

            bool full = (end == start);
            Node p = start;
            bool again;
            do
            {
                again = false;
                if (p != p.next && !p.steiner && (Equals(p, p.next) || Area(p.prev, p, p.next) == 0))
                {
                    if (full || p == end) end = p.prev;
                    filteredOut = true;
                    RemoveNode(p);
                    p = p.prev;
                    again = true;
                }
                else if (full || p != end)
                {
                    p = p.next;
                    again = !full;
                }
            } while (again || p != end);

            return end;
        }

        private static void EarcutLinked(Node ear, List<int> triangles)
        {
            if (ear == null) return;
            Node stop = ear;
            bool cured = false;

            while (ear.prev != ear.next)
            {
                Node prev = ear.prev;
                Node next = ear.next;

                if (Area(prev, ear, next) < 0 && IsEar(ear))
                {
                    triangles.Add(prev.i);
                    triangles.Add(ear.i);
                    triangles.Add(next.i);

                    RemoveNode(ear);
                    ear = next;
                    stop = next;
                    continue;
                }

                ear = next;

                if (ear == stop)
                {
                    filteredOut = false;
                    ear = FilterPoints(ear);
                    if (filteredOut) { stop = ear; continue; }

                    if (!cured)
                    {
                        ear = CureLocalIntersections(ear, triangles);
                        stop = ear;
                        cured = true;
                        continue;
                    }

                    int beforeStack = splitStack.Count;
                    SplitEarcut(ear);
                    if (splitStack.Count == beforeStack)
                    {
                        // Earcut takıldığında kalan poligonu fan üçgenleme ile %100 kapatır (delik kalmasını önler)
                        while (ear != null && ear.prev != ear.next && ear.next.next != ear)
                        {
                            triangles.Add(ear.prev.i);
                            triangles.Add(ear.i);
                            triangles.Add(ear.next.i);
                            RemoveNode(ear);
                            ear = ear.next;
                        }
                        if (ear != null && ear.prev != ear.next)
                        {
                            triangles.Add(ear.prev.i);
                            triangles.Add(ear.i);
                            triangles.Add(ear.next.i);
                        }
                    }
                    break;
                }
            }
        }

        private static bool IsEar(Node ear)
        {
            Node a = ear.prev, b = ear, c = ear.next;
            double ax = a.x, bx = b.x, cx = c.x;
            double ay = a.y, by = b.y, cy = c.y;

            double x0 = Math.Min(ax, Math.Min(bx, cx));
            double y0 = Math.Min(ay, Math.Min(by, cy));
            double x1 = Math.Max(ax, Math.Max(bx, cx));
            double y1 = Math.Max(ay, Math.Max(by, cy));

            Node p = c.next;
            while (p != a)
            {
                if (p.x >= x0 && p.x <= x1 && p.y >= y0 && p.y <= y1 &&
                    !(ax == p.x && ay == p.y) &&
                    PointInTriangle(ax, ay, bx, by, cx, cy, p.x, p.y) &&
                    Area(p.prev, p, p.next) >= 0)
                {
                    return false;
                }
                p = p.next;
            }
            return true;
        }

        private static Node CureLocalIntersections(Node start, List<int> triangles)
        {
            Node p = start;
            bool cured = false;
            do
            {
                Node a = p.prev;
                Node b = p.next.next;

                if (Intersects(a, p, p.next, b, false) && LocallyInside(a, b) && LocallyInside(b, a))
                {
                    triangles.Add(a.i);
                    triangles.Add(p.i);
                    triangles.Add(b.i);

                    RemoveNode(p);
                    RemoveNode(p.next);

                    p = start = b;
                    cured = true;
                }
                p = p.next;
            } while (p != start);

            return cured ? FilterPoints(p) : p;
        }

        private static void SplitEarcut(Node start)
        {
            Node a = start;
            do
            {
                Node b = a.next.next;
                while (b != a.prev)
                {
                    if (a.i != b.i && IsValidDiagonal(a, b))
                    {
                        Node c = SplitPolygon(a, b);
                        a = FilterPoints(a, a.next);
                        c = FilterPoints(c, c.next);
                        splitStack.Add(c);
                        splitStack.Add(a);
                        return;
                    }
                    b = b.next;
                }
                a = a.next;
            } while (a != start);
        }

        private static Node EliminateHoles(List<double> data, List<int> holeIndices, Node outerNode, int dim)
        {
            List<Node> queue = new List<Node>();
            int len = holeIndices.Count;
            for (int i = 0; i < len; i++)
            {
                int start = holeIndices[i] * dim;
                int end = i < len - 1 ? holeIndices[i + 1] * dim : data.Count;
                Node list = LinkedList(data, start, end, dim, false);
                if (list == list.next) list.steiner = true;
                queue.Add(GetLeftmost(list));
            }

            queue.Sort((a, b) =>
            {
                int c = a.x.CompareTo(b.x);
                if (c != 0) return c;
                c = a.y.CompareTo(b.y);
                if (c != 0) return c;
                double slopeA = (a.next.x != a.x) ? (a.next.y - a.y) / (a.next.x - a.x) : 0;
                double slopeB = (b.next.x != b.x) ? (b.next.y - b.y) / (b.next.x - b.x) : 0;
                return slopeA.CompareTo(slopeB);
            });

            for (int i = 0; i < queue.Count; i++)
            {
                outerNode = EliminateHole(queue[i], outerNode);
            }

            return FilterPoints(outerNode);
        }

        private static Node EliminateHole(Node hole, Node outerNode)
        {
            Node bridge = FindHoleBridge(hole, outerNode);
            if (bridge == null) return outerNode;

            Node bridgeReverse = SplitPolygon(bridge, hole);

            FilterPoints(bridgeReverse.prev, bridgeReverse);

            Node a = bridge.prev;
            if (Area(a, bridge, hole) == 0 && (a.x - bridge.x) * (hole.x - bridge.x) + (a.y - bridge.y) * (hole.y - bridge.y) < 0)
                return bridge;

            return FilterPoints(bridge, bridge.next);
        }

        private static Node FindHoleBridge(Node hole, Node outerNode)
        {
            Node p = outerNode;
            double hx = hole.x, hy = hole.y;
            double qx = -double.MaxValue;
            Node m = null;

            if (Equals(hole, p)) return p;

            do
            {
                if (Equals(hole, p.next)) return p.next;
                else if (hy <= p.y && hy >= p.next.y && p.next.y != p.y)
                {
                    double x = p.x + (hy - p.y) * (p.next.x - p.x) / (p.next.y - p.y);
                    if (x <= hx && x > qx)
                    {
                        qx = x;
                        m = p.x < p.next.x ? p : p.next;
                        if (x == hx) return m;
                    }
                }
                p = p.next;
            } while (p != outerNode);

            if (m == null) return null;

            double mx = m.x, my = m.y;
            double tanMin = double.MaxValue;
            Node stop = m;
            p = m;

            do
            {
                if (hx >= p.x && p.x >= mx && hx != p.x &&
                    PointInTriangle(hy < my ? hx : qx, hy, mx, my, hy < my ? qx : hx, hy, p.x, p.y))
                {
                    double tan = Math.Abs(hy - p.y) / (hx - p.x);

                    if ((LocallyInside(p, hole) || (p.y == hy && p.next.y == hy && p.next.x > hx)) &&
                        (tan < tanMin || (tan == tanMin && (p.x > m.x || (p.x == m.x && SectorContainsSector(m, p))))))
                    {
                        m = p;
                        tanMin = tan;
                    }
                }
                p = p.next;
            } while (p != stop);

            return m;
        }

        private static bool SectorContainsSector(Node m, Node p)
        {
            return Area(m.prev, m, p.prev) < 0 && Area(p.next, m, m.next) < 0;
        }

        private static Node GetLeftmost(Node start)
        {
            Node p = start, leftmost = start;
            do
            {
                if (p.x < leftmost.x || (p.x == leftmost.x && p.y < leftmost.y)) leftmost = p;
                p = p.next;
            } while (p != start);
            return leftmost;
        }

        private static bool PointInTriangle(double ax, double ay, double bx, double by, double cx, double cy, double px, double py)
        {
            return (cx - px) * (ay - py) >= (ax - px) * (cy - py) &&
                   (ax - px) * (by - py) >= (bx - px) * (ay - py) &&
                   (bx - px) * (cy - py) >= (cx - px) * (by - py);
        }

        private static bool IsValidDiagonal(Node a, Node b)
        {
            bool zeroLength = Equals(a, b) && Area(a.prev, a, a.next) > 0 && Area(b.prev, b, b.next) > 0;
            return a.next.i != b.i && (zeroLength || (LocallyInside(a, b) && LocallyInside(b, a) &&
                (Area(a.prev, a, b.prev) != 0 || Area(a, b.prev, b) != 0))) &&
                !IntersectsPolygon(a, b) && (zeroLength || MiddleInside(a, b));
        }

        private static double Area(Node p, Node q, Node r)
        {
            return (q.y - p.y) * (r.x - q.x) - (q.x - p.x) * (r.y - q.y);
        }

        private static bool Intersects(Node p1, Node q1, Node p2, Node q2, bool includeBoundary = true)
        {
            double o1 = Area(p1, q1, p2);
            double o2 = Area(p1, q1, q2);
            double o3 = Area(p2, q2, p1);
            double o4 = Area(p2, q2, q1);

            if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0))) return true;

            if (!includeBoundary) return false;

            if (o1 == 0 && OnSegment(p1, p2, q1)) return true;
            if (o2 == 0 && OnSegment(p1, q2, q1)) return true;
            if (o3 == 0 && OnSegment(p2, p1, q2)) return true;
            if (o4 == 0 && OnSegment(p2, q1, q2)) return true;

            return false;
        }

        private static bool OnSegment(Node p, Node q, Node r)
        {
            return q.x <= Math.Max(p.x, r.x) && q.x >= Math.Min(p.x, r.x) &&
                   q.y <= Math.Max(p.y, r.y) && q.y >= Math.Min(p.y, r.y);
        }

        private static bool IntersectsPolygon(Node a, Node b)
        {
            double minX = Math.Min(a.x, b.x), maxX = Math.Max(a.x, b.x);
            double minY = Math.Min(a.y, b.y), maxY = Math.Max(a.y, b.y);

            Node p = a;
            do
            {
                Node n = p.next;
                if ((p.x > maxX && n.x > maxX) || (p.x < minX && n.x < minX) ||
                    (p.y > maxY && n.y > maxY) || (p.y < minY && n.y < minY))
                {
                    p = n;
                    continue;
                }
                if (p.i != a.i && n.i != a.i && p.i != b.i && n.i != b.i &&
                    Intersects(p, n, a, b)) return true;
                p = n;
            } while (p != a);

            return false;
        }

        private static bool LocallyInside(Node a, Node b)
        {
            return Area(a.prev, a, a.next) < 0 ?
                Area(a, b, a.next) >= 0 && Area(a, a.prev, b) >= 0 :
                Area(a, b, a.prev) < 0 || Area(a, a.next, b) < 0;
        }

        private static bool MiddleInside(Node a, Node b)
        {
            Node p = a;
            bool inside = false;
            double px = (a.x + b.x) / 2.0;
            double py = (a.y + b.y) / 2.0;
            do
            {
                Node n = p.next;
                if (((p.y > py) != (n.y > py)) && (px < (n.x - p.x) * (py - p.y) / (n.y - p.y) + p.x))
                    inside = !inside;
                p = n;
            } while (p != a);

            return inside;
        }

        private static Node SplitPolygon(Node a, Node b)
        {
            Node a2 = new Node(a.i, a.x, a.y);
            Node b2 = new Node(b.i, b.x, b.y);
            Node an = a.next;
            Node bp = b.prev;

            a.next = b;
            b.prev = a;

            a2.next = an;
            an.prev = a2;

            b2.next = a2;
            a2.prev = b2;

            bp.next = b2;
            b2.prev = bp;

            return b2;
        }
    }

    // ==========================================
    // 2. 3D SOLID MESH STRUCTURES
    // ==========================================
    public struct Vec3
    {
        public double x, y, z;
        public Vec3(double x, double y, double z) { this.x = x; this.y = y; this.z = z; }
    }

    public struct Tri
    {
        public int v1, v2, v3;
        public Tri(int v1, int v2, int v3) { this.v1 = v1; this.v2 = v2; this.v3 = v3; }
    }

    public class SolidMesh
    {
        public List<Vec3> Vertices = new List<Vec3>();
        public List<Tri> Triangles = new List<Tri>();

        public int AddVertex(double x, double y, double z)
        {
            Vertices.Add(new Vec3(x, y, z));
            return Vertices.Count - 1;
        }

        public void AddTriangle(int v1, int v2, int v3)
        {
            Triangles.Add(new Tri(v1, v2, v3));
        }

        public double ComputeSignedVolume()
        {
            double vol = 0;
            foreach (var t in Triangles)
            {
                Vec3 a = Vertices[t.v1], b = Vertices[t.v2], c = Vertices[t.v3];
                double crossX = b.y * c.z - b.z * c.y;
                double crossY = b.z * c.x - b.x * c.z;
                double crossZ = b.x * c.y - b.y * c.x;
                vol += (a.x * crossX + a.y * crossY + a.z * crossZ) / 6.0;
            }
            return vol;
        }
    }

    private static double PolygonArea(List<PointF> pts)
    {
        double area = 0;
        int n = pts.Count;
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            area += pts[i].X * pts[j].Y - pts[j].X * pts[i].Y;
        }
        return area * 0.5;
    }

    private static bool PointInPolygon(PointF pt, List<PointF> poly)
    {
        bool inside = false;
        int n = poly.Count;
        for (int i = 0, j = n - 1; i < n; j = i++)
        {
            if (((poly[i].Y > pt.Y) != (poly[j].Y > pt.Y)) &&
                (pt.X < (poly[j].X - poly[i].X) * (pt.Y - poly[i].Y) / (poly[j].Y - poly[i].Y) + poly[i].X))
            {
                inside = !inside;
            }
        }
        return inside;
    }

    // OffsetContour'un ürettiği kontur geçerli mi? (kendini kesme, ters dönme, çakışık nokta)
    private static bool IsValidOffsetContour(List<PointF> c, List<PointF> orig)
    {
        if (c == null || c.Count < 3) return false;

        double area = PolygonArea(c);
        double origArea = PolygonArea(orig);
        if (Math.Abs(origArea) < 1e-9) return false;
        if (Math.Sign(area) != Math.Sign(origArea)) return false;
        if (Math.Abs(area) < Math.Abs(origArea) * 0.05) return false;

        int n = c.Count;
        for (int i = 0; i < n; i++)
        {
            PointF a = c[i];
            PointF b = c[(i + 1) % n];
            if (Math.Abs(a.X - b.X) < 1e-3 && Math.Abs(a.Y - b.Y) < 1e-3) return false;
        }

        // Kendini kesme testi (komşu kenarlar hariç)
        for (int i = 0; i < n; i++)
        {
            int i2 = (i + 1) % n;
            for (int j = i + 1; j < n; j++)
            {
                int j2 = (j + 1) % n;
                if (i == j || i2 == j || j2 == i) continue;
                if (SegmentsIntersect(c[i], c[i2], c[j], c[j2])) return false;
            }
        }
        return true;
    }

    private static double Cross2(PointF a, PointF b, PointF c)
    {
        return (b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X);
    }

    private static bool OnSegment(PointF a, PointF b, PointF p)
    {
        return Math.Min(a.X, b.X) - 1e-9 <= p.X && p.X <= Math.Max(a.X, b.X) + 1e-9 &&
               Math.Min(a.Y, b.Y) - 1e-9 <= p.Y && p.Y <= Math.Max(a.Y, b.Y) + 1e-9;
    }

    private static bool SegmentsIntersect(PointF p1, PointF p2, PointF p3, PointF p4)
    {
        double d1 = Cross2(p3, p4, p1);
        double d2 = Cross2(p3, p4, p2);
        double d3 = Cross2(p1, p2, p3);
        double d4 = Cross2(p1, p2, p4);

        if (((d1 > 1e-9 && d2 < -1e-9) || (d1 < -1e-9 && d2 > 1e-9)) &&
            ((d3 > 1e-9 && d4 < -1e-9) || (d3 < -1e-9 && d4 > 1e-9)))
            return true;

        if (Math.Abs(d1) <= 1e-9 && OnSegment(p3, p4, p1)) return true;
        if (Math.Abs(d2) <= 1e-9 && OnSegment(p3, p4, p2)) return true;
        if (Math.Abs(d3) <= 1e-9 && OnSegment(p1, p2, p3)) return true;
        if (Math.Abs(d4) <= 1e-9 && OnSegment(p1, p2, p4)) return true;

        return false;
    }

    // Güvenli offset: tam pahı dener, kontur bozulursa yarıya/çeyreğe düşer,
    // en sonunda pahsız (nominal) kontura döner. Böylece mesh her zaman kapalı kalır.
    public static List<PointF> SafeOffsetContour(List<PointF> pts, double delta, bool isHole)
    {
        if (Math.Abs(delta) < 1e-5) return new List<PointF>(pts);
        double[] factors = new double[] { 1.0, 0.5, 0.25 };
        foreach (double f in factors)
        {
            List<PointF> off = OffsetContour(pts, delta * f, isHole);
            if (IsValidOffsetContour(off, pts)) return off;
        }
        return new List<PointF>(pts);
    }

    public static List<PointF> OffsetContour(List<PointF> pts, double delta, bool isHole)
    {
        int n = pts.Count;
        if (n < 3 || Math.Abs(delta) < 1e-5) return new List<PointF>(pts);

        double area = 0;
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            area += pts[i].X * pts[j].Y - pts[j].X * pts[i].Y;
        }

        double effDelta = isHole ? -delta : delta;
        double dir = (area > 0) ? 1.0 : -1.0;

        List<PointF> result = new List<PointF>(n);
        PointF[] normals = new PointF[n];

        for (int i = 0; i < n; i++)
        {
            int next = (i + 1) % n;
            double dx = pts[next].X - pts[i].X;
            double dy = pts[next].Y - pts[i].Y;
            double len = Math.Sqrt(dx * dx + dy * dy);
            if (len < 1e-6) normals[i] = new PointF(0, 0);
            else normals[i] = new PointF((float)(dir * dy / len), (float)(-dir * dx / len));
        }

        for (int i = 0; i < n; i++)
        {
            int prev = (i - 1 + n) % n;
            PointF n1 = normals[prev];
            PointF n2 = normals[i];

            double dot = n1.X * n2.X + n1.Y * n2.Y;
            double bisectX = n1.X + n2.X;
            double bisectY = n1.Y + n2.Y;
            double bisectLen = Math.Sqrt(bisectX * bisectX + bisectY * bisectY);

            if (bisectLen < 1e-4)
            {
                result.Add(new PointF((float)(pts[i].X + n2.X * effDelta), (float)(pts[i].Y + n2.Y * effDelta)));
            }
            else
            {
                double miterScale = 2.0 / (1.0 + Math.Max(-0.5, dot));
                if (miterScale > 2.0) miterScale = 2.0;
                double shift = effDelta * (miterScale / bisectLen);
                result.Add(new PointF((float)(pts[i].X + bisectX * shift), (float)(pts[i].Y + bisectY * shift)));
            }
        }
        return result;
    }

    public static List<RectangleF> GetNaturalCharBounds(Graphics g, string text, Font font, StringFormat sf)
    {
        List<RectangleF> list = new List<RectangleF>();
        if (string.IsNullOrEmpty(text)) return list;
        int total = text.Length;
        int batchSize = 32;

        for (int start = 0; start < total; start += batchSize)
        {
            int count = Math.Min(batchSize, total - start);
            CharacterRange[] ranges = new CharacterRange[count];
            for (int i = 0; i < count; i++) ranges[i] = new CharacterRange(start + i, 1);

            sf.SetMeasurableCharacterRanges(ranges);
            Region[] regions = g.MeasureCharacterRanges(text, font, new RectangleF(0, 0, 100000, 10000), sf);
            for (int i = 0; i < regions.Length; i++)
            {
                list.Add(regions[i].GetBounds(g));
                regions[i].Dispose();
            }
        }
        return list;
    }

    // ==========================================
    // 3. 360-DEGREE PRECISE RADIUS PROFILE
    // ==========================================
    private static readonly double[] DegKeys = new double[] {
        0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 90, 95,
        100, 105, 110, 115, 120, 125, 130, 135, 140, 145, 150, 155, 160, 165, 170, 175,
        180, 185, 190, 195, 200, 205, 210, 215, 220, 225, 230, 235, 240, 245, 250, 255,
        260, 265, 270, 275, 280, 285, 290, 295, 300, 305, 310, 315, 320, 325, 330, 335,
        340, 345, 350, 355, 360
    };
    private static readonly double[] RValues = new double[] {
        6.042, 6.020, 5.990, 5.968, 6.200, 6.651, 6.917, 6.943, 6.942, 6.791, 6.403, 6.340,
        6.358, 6.319, 6.067, 5.771, 5.887, 6.331, 6.310, 5.849, 5.769, 5.777, 5.783, 5.792,
        5.802, 5.820, 5.827, 5.842, 5.863, 5.888, 5.901, 5.932, 5.952, 5.972, 6.001, 6.015,
        6.036, 6.061, 6.093, 6.119, 6.140, 6.159, 6.177, 6.199, 6.222, 6.242, 6.256, 6.268,
        6.278, 6.290, 6.301, 6.307, 6.311, 6.312, 6.313, 6.311, 6.310, 6.305, 6.298, 6.290,
        6.281, 6.262, 6.254, 6.234, 6.216, 6.200, 6.182, 6.161, 6.135, 6.107, 6.084, 6.063,
        6.042
    };

    public static double GetInterpolatedRadius(double deg)
    {
        while (deg < 0) deg += 360.0;
        while (deg >= 360.0) deg -= 360.0;
        for (int i = 0; i < DegKeys.Length - 1; i++)
        {
            if (deg >= DegKeys[i] && deg <= DegKeys[i + 1])
            {
                double t = (deg - DegKeys[i]) / (DegKeys[i + 1] - DegKeys[i]);
                return RValues[i] + t * (RValues[i + 1] - RValues[i]);
            }
        }
        return 6.10;
    }

    // ==========================================
    // 4. CYLINDRICAL DISTRIBUTED TEXT GENERATION
    // ==========================================
    // ==========================================
    // 4. CYLINDRICAL DISTRIBUTED TEXT GENERATION (WITH AUTO-FIT)
    // ==========================================
    // ==========================================
    // 4. CYLINDRICAL DISTRIBUTED TEXT GENERATION (WITH AUTO-FIT & ROBUST TOPOLOGY)
    // ==========================================
    // ==========================================
    // 3.5 GENERATOR MODES (İSİMLİ, SIRALI, MARKA TİPİ)
    // ==========================================
    public enum GeneratorMode
    {
        IsimliKlips,    // Mode 1: Kişiye Özel İsim & Telefon Klipsi
        SiraliKlips,    // Mode 2: Numaralı Seri Klipsler (2 Tabla Multi-Plate)
        MarkaTipi       // Mode 3: Kesiksiz Yuvarlak Kapalı Marka Halkası
    }

    // ==========================================
    // 4. CYLINDRICAL DISTRIBUTED TEXT GENERATION (ARIAL BOLD + ROBUST TOPOLOGY)
    // ==========================================
    // Kullanıcı G yazdığında tik seçiliyse otomatik Ğ yapıcı, seçili değilse şapkasız G yapıcı; 'i' harfini (örn: BEKiR) daima korur:
    // Kabartma yazının alt kenarı için sarkma önleyici pah açısı (dikeyden derece).
    // 45° = FDM'de desteksiz basılabilen güvenli eğim. 0 = pah kapalı (eski radyal duvarlar).
    public static double DefaultOverhangChamferDeg = 0.0;

    // Son yazı üretiminde bant sınırı yüzünden küçültme olduysa açıklaması (yoksa null)
    [ThreadStatic] public static string LastTextFitNote;

    /// <summary>
    /// Harf gövdesine dokunmadan yalnızca aksan bölgelerini (H yüksekliğinin üstü ve taban çizgisinin altı)
    /// k oranında dikeyde sıkıştırır. k = 1 değişiklik yapmaz.
    /// </summary>
    public static GraphicsPath CompactAccents(GraphicsPath src, float capTop, float baseline, float k)
    {
        if (src == null || src.PointCount == 0 || k >= 0.999f) return src;
        PointF[] pts = src.PathPoints;
        byte[] types = src.PathTypes;
        for (int i = 0; i < pts.Length; i++)
        {
            float y = pts[i].Y;
            if (y < capTop) y = capTop - (capTop - y) * k;
            else if (y > baseline) y = baseline + (y - baseline) * k;
            pts[i] = new PointF(pts[i].X, y);
        }
        GraphicsPath dst = new GraphicsPath(pts, types, src.FillMode);
        src.Dispose();
        return dst;
    }

    /// <summary>
    /// Aksanların banda sığması için gereken sıkıştırma oranı (0.45 - 1). Tüm değerler aynı birimde (ör. mm).
    /// </summary>
    public static double AccentCompressionFactor(double capOuterH, double aboveH, double belowH, double allowedH)
    {
        double need = aboveH + belowH;
        if (need <= 1e-6) return 1.0;
        double avail = allowedH - capOuterH;
        if (avail >= need) return 1.0;
        return Math.Max(0.45, Math.Min(1.0, avail / need));
    }

    public static string ProcessTextWithSoftG(string input, bool useSoftG)
    {
        if (string.IsNullOrEmpty(input)) return input;
        // Tik seçili değilse: Kullanıcının yazdığı metin harfi harfine aynen korunur!
        if (!useSoftG)
        {
            return input;
        }

        // Türkçe Karakter Tiki seçili ise:
        // i -> İ, ı -> I, ğ -> Ğ, ş -> Ş, ç -> Ç, ö -> Ö, ü -> Ü
        // Normal C, S, G harfleri ASLA Ç, Ş, Ğ yapılmaz! (C->C, S->S, G->G kalır)
        StringBuilder sb = new StringBuilder();
        foreach (char c in input)
        {
            if (c == 'i' || c == 'İ')
            {
                sb.Append('İ');
            }
            else if (c == 'ı' || c == 'I')
            {
                sb.Append('I');
            }
            else if (c == 'ğ' || c == 'Ğ')
            {
                sb.Append('Ğ');
            }
            else if (c == 'ş' || c == 'Ş')
            {
                sb.Append('Ş');
            }
            else if (c == 'ç' || c == 'Ç')
            {
                sb.Append('Ç');
            }
            else if (c == 'ö' || c == 'Ö')
            {
                sb.Append('Ö');
            }
            else if (c == 'ü' || c == 'Ü')
            {
                sb.Append('Ü');
            }
            else
            {
                // Normal harfleri standart büyüt (c->C, s->S, g->G)
                sb.Append(char.ToUpper(c, new CultureInfo("tr-TR")));
            }
        }
        return sb.ToString();
    }

    // Karakter Yolu Üretici: Türkçe harfleri (Ğ, Ş, Ç, İ, Ö, Ü) noktasız büyük harf boyutuna eşitleyen sağlam manifold glifler
    private static void FitPathHeightToBaseChar(GraphicsPath gp, char baseChar, FontFamily ff, int style, float emSize, StringFormat sf)
    {
        if (gp == null || gp.PointCount == 0) return;
        using (GraphicsPath gpBase = new GraphicsPath())
        {
            gpBase.AddString(baseChar.ToString(), ff, style, emSize, new PointF(0, 0), sf);
            gpBase.Flatten(null, 0.20f);
            RectangleF bBase = gpBase.GetBounds();
            gp.Flatten(null, 0.20f);
            RectangleF bCur = gp.GetBounds();
            if (bBase.Height > 1f && bCur.Height > 1f)
            {
                float scaleY = bBase.Height / bCur.Height;
                using (Matrix m = new Matrix())
                {
                    m.Translate(0f, bBase.Top);
                    m.Scale(1f, scaleY);
                    m.Translate(0f, -bCur.Top);
                    gp.Transform(m);
                }
            }
        }
    }

    public static GraphicsPath CreateCharPath(char c, FontFamily ff, int style, float emSize, StringFormat sf, bool useTurkishFix = false)
    {
        GraphicsPath gp = new GraphicsPath();

        // Türkçe harf desteği kapalıysa fontun kendi doğal glifi ve doğal boyu kullanılır.
        gp.AddString(c.ToString(), ff, style, emSize, new PointF(0, 0), sf);
        if (!useTurkishFix)
            return gp;

        // Türkçe harf desteği AÇIKSA: Ğ->G, İ->I, Ö->O, Ü->U, Ş->S, Ç->C ile birebir aynı dikey boyda olmalı!
        char baseMatch = '\0';
        if (c == 'Ğ' || c == 'ğ') baseMatch = 'G';
        else if (c == 'İ' || c == 'i') baseMatch = 'I';
        else if (c == 'Ö' || c == 'ö') baseMatch = 'O';
        else if (c == 'Ü' || c == 'ü') baseMatch = 'U';
        else if (c == 'Ş' || c == 'ş') baseMatch = 'S';
        else if (c == 'Ç' || c == 'ç') baseMatch = 'C';

        if (gp.PointCount > 0)
        {
            if (baseMatch != '\0')
                FitPathHeightToBaseChar(gp, baseMatch, ff, style, emSize, sf);
            return gp;
        }

        // Font bu Türkçe harfi içermiyorsa: aşağıdaki yedek glifler (ve yine temel harf boyuna eşitlenir)
        gp.Reset();

        // 1. Ğ glifi: G gövdesine bağlı, boyutu bozmayan kompakt şapka
        if (c == 'Ğ' || c == 'ğ')
        {
            gp.AddString("G", ff, style, emSize, new PointF(0, 0), sf);
            RectangleF bG = gp.GetBounds();

            PointF[] origBreve = new PointF[] {
                new PointF(53.15f, 0.65f), new PointF(52.85f, 3.90f), new PointF(52.00f, 6.90f),
                new PointF(50.50f, 9.60f), new PointF(48.45f, 12.00f), new PointF(45.95f, 14.00f),
                new PointF(43.10f, 15.40f), new PointF(39.90f, 16.25f), new PointF(36.35f, 16.55f),
                new PointF(32.95f, 16.30f), new PointF(29.95f, 15.45f), new PointF(27.30f, 14.10f),
                new PointF(25.00f, 12.20f), new PointF(23.15f, 9.85f), new PointF(21.85f, 7.15f),
                new PointF(21.05f, 4.05f), new PointF(20.80f, 0.65f), new PointF(27.65f, 0.65f),
                new PointF(27.80f, 2.15f), new PointF(28.30f, 3.45f), new PointF(29.10f, 4.65f),
                new PointF(30.20f, 5.65f), new PointF(33.05f, 7.05f), new PointF(36.35f, 7.55f),
                new PointF(40.35f, 7.10f), new PointF(43.45f, 5.70f), new PointF(44.65f, 4.70f),
                new PointF(45.50f, 3.55f), new PointF(46.00f, 2.20f), new PointF(46.15f, 0.65f)
            };

            float targetBottomY = bG.Top + 1.20f;
            float targetTopY = bG.Top - 6.50f;

            PointF[] attachedBreve = new PointF[origBreve.Length];
            float origCenterX = 36.975f;
            float centerX = bG.X + bG.Width * 0.50f;

            for (int i = 0; i < origBreve.Length; i++)
            {
                float t = (16.55f - origBreve[i].Y) / 15.90f;
                float newY = targetBottomY - (t * (targetBottomY - targetTopY));
                float newX = centerX + (origBreve[i].X - origCenterX);
                attachedBreve[i] = new PointF(newX, newY);
            }

            gp.AddPolygon(attachedBreve);
            FitPathHeightToBaseChar(gp, 'G', ff, style, emSize, sf);
            return gp;
        }

        // 2. İ glifi: Standart I boyutunda (tavanı ve tabanı I ile birebir eşit), tek parça manifold gövde, belirgin yuvarlak başlıklı ve çentikli büyük İ
        if (c == 'İ' || c == 'i')
        {
            GraphicsPath gpRef = new GraphicsPath();
            gpRef.AddString("H", ff, style, emSize, new PointF(0, 0), sf);
            RectangleF bRef = gpRef.GetBounds();
            float refH = bRef.Height > 0 ? bRef.Height : emSize * 0.72f;
            float refTop = bRef.Top;
            float refBottom = bRef.Bottom;

            GraphicsPath gpI = new GraphicsPath();
            gpI.AddString("I", ff, style, emSize, new PointF(0, 0), sf);
            gpI.Flatten(null, 0.20f);
            RectangleF bI = gpI.GetBounds();

            float stemW = bI.Width;
            try
            {
                float yMid = bI.Top + bI.Height * 0.5f;
                PointF[] iPts = gpI.PathPoints;
                byte[] iTypes = gpI.PathTypes;
                float minMidX = float.MaxValue, maxMidX = float.MinValue;
                int segStart = 0;
                for (int pi = 0; pi < iPts.Length; pi++)
                {
                    bool isClose = (iTypes[pi] & 0x80) != 0;
                    bool nextStart = (pi + 1 < iPts.Length && (iTypes[pi + 1] & 0x07) == 0);
                    if (isClose || nextStart || pi == iPts.Length - 1)
                    {
                        for (int pk = segStart; pk <= pi; pk++)
                        {
                            PointF pa = iPts[pk];
                            PointF pc = iPts[(pk == pi) ? segStart : (pk + 1)];
                            if ((pa.Y <= yMid && pc.Y > yMid) || (pc.Y <= yMid && pa.Y > yMid))
                            {
                                float ix = pa.X + (yMid - pa.Y) * (pc.X - pa.X) / (pc.Y - pa.Y);
                                if (ix < minMidX) minMidX = ix;
                                if (ix > maxMidX) maxMidX = ix;
                            }
                        }
                        segStart = pi + 1;
                    }
                }
                if (maxMidX > minMidX) stemW = maxMidX - minMidX;
            }
            catch { }
            float dotD = Math.Min(stemW * 1.50f, stemW + refH * 0.08f); // Serif tırnaklarından bağımsız orantılı yuvarlak başlık
            float dotH = refH * 0.24f;  // Belirgin nokta yüksekliği (~17 birim = 0.82 mm)
            float cx = bI.Left + bI.Width * 0.5f;

            float dotCenterY = refTop + dotH * 0.5f;
            float rx = dotD * 0.5f;
            float ry = dotH * 0.5f;

            float waistY = refTop + dotH * 0.85f;
            float waistW = stemW * 0.70f; // İçe kıvrılan belirgin V-çentik

            List<PointF> poly = new List<PointF>();
            poly.Add(new PointF(cx - stemW * 0.5f, refBottom));
            poly.Add(new PointF(cx - stemW * 0.5f, waistY + 2.0f));
            poly.Add(new PointF(cx - waistW * 0.5f, waistY));

            int numArcSteps = 16;
            double angleStart = Math.PI * 1.15;
            double angleEnd = -Math.PI * 0.15;
            for (int k = 0; k <= numArcSteps; k++)
            {
                double t = (double)k / numArcSteps;
                double angle = angleStart + t * (angleEnd - angleStart);
                float px = cx + (float)(rx * Math.Cos(angle));
                float py = dotCenterY - (float)(ry * Math.Sin(angle));
                poly.Add(new PointF(px, py));
            }

            poly.Add(new PointF(cx + waistW * 0.5f, waistY));
            poly.Add(new PointF(cx + stemW * 0.5f, waistY + 2.0f));
            poly.Add(new PointF(cx + stemW * 0.5f, refBottom));

            gp.AddPolygon(poly.ToArray());
            return gp;
        }

        // 3. Ö glifi: O gövdesine tam birleşik tek parça dış kontur (iki belirgin tepe noktası) + iç delik, tavanı ve tabanı standart harfle birebir eşit büyük Ö
        if (c == 'Ö' || c == 'ö')
        {
            GraphicsPath gpRef = new GraphicsPath();
            gpRef.AddString("H", ff, style, emSize, new PointF(0, 0), sf);
            RectangleF bRef = gpRef.GetBounds();
            float refH = bRef.Height > 0 ? bRef.Height : emSize * 0.72f;
            float refTop = bRef.Top;
            float refBottom = bRef.Bottom;

            GraphicsPath gpO = new GraphicsPath();
            gpO.AddString("O", ff, style, emSize, new PointF(0, 0), sf);
            gpO.Flatten(null, 0.20f);

            PointF[] pts = gpO.PathPoints;
            byte[] types = gpO.PathTypes;
            List<List<PointF>> contours = new List<List<PointF>>();
            List<PointF> cur = new List<PointF>();
            for (int i = 0; i < pts.Length; i++)
            {
                if ((types[i] & 0x07) == 0 && cur.Count > 0)
                {
                    contours.Add(cur);
                    cur = new List<PointF>();
                }
                cur.Add(pts[i]);
                if ((types[i] & 0x80) != 0)
                {
                    contours.Add(cur);
                    cur = new List<PointF>();
                }
            }
            if (cur.Count > 0) contours.Add(cur);

            List<PointF> outer = (contours.Count > 1 && contours[1].Count > contours[0].Count) ? contours[1] : (contours.Count > 0 ? contours[0] : new List<PointF>());
            List<PointF> hole = (contours.Count > 1 && contours[1].Count <= contours[0].Count) ? contours[1] : (contours.Count > 1 ? contours[0] : new List<PointF>());

            RectangleF bO = gpO.GetBounds();
            float cx = bO.Left + bO.Width * 0.5f;

            float dotW = bO.Width * 0.28f;
            float dotH = refH * 0.22f;
            float sp = bO.Width * 0.22f;

            float bodyTop = refTop + dotH * 0.65f;
            float scaleY = (refBottom - bodyTop) / (refBottom - bO.Top);

            List<PointF> scaledHole = new List<PointF>();
            foreach (var p in hole)
            {
                float ny = refBottom - (refBottom - p.Y) * scaleY;
                scaledHole.Add(new PointF(p.X, ny));
            }

            float cxL = cx - sp;
            float cxR = cx + sp;
            float rx = dotW * 0.55f;

            List<PointF> unifiedOuter = new List<PointF>();
            int numSteps = 72;
            for (int i = 0; i < numSteps; i++)
            {
                double angle = (2.0 * Math.PI * i) / numSteps;
                float cosA = (float)Math.Cos(angle);
                float sinA = (float)Math.Sin(angle);

                float px = cx + (bO.Width * 0.5f) * cosA;
                float py;

                if (sinA >= 0)
                {
                    py = bodyTop + ((refBottom - bodyTop) * 0.5f) * (1.0f + sinA);
                }
                else
                {
                    float distL = Math.Abs(px - cxL);
                    float distR = Math.Abs(px - cxR);

                    float bumpL = 0;
                    if (distL < rx)
                    {
                        float t = distL / rx;
                        bumpL = (float)Math.Sqrt(Math.Max(0f, 1.0f - t * t)) * (bodyTop - refTop);
                    }

                    float bumpR = 0;
                    if (distR < rx)
                    {
                        float t = distR / rx;
                        bumpR = (float)Math.Sqrt(Math.Max(0f, 1.0f - t * t)) * (bodyTop - refTop);
                    }

                    float bump = Math.Max(bumpL, bumpR);
                    float nominalTop = bodyTop + ((refBottom - bodyTop) * 0.5f) * (1.0f + sinA);
                    py = Math.Min(nominalTop, bodyTop - bump);
                }

                unifiedOuter.Add(new PointF(px, py));
            }

            gp.AddPolygon(unifiedOuter.ToArray());
            if (scaledHole.Count > 2) gp.AddPolygon(scaledHole.ToArray());
            return gp;
        }

        // 4. Ü glifi: U bacaklarına tam birleşik iki belirgin yuvarlak başlık (nokta), tavanı ve tabanı standart harfle birebir eşit büyük Ü
        if (c == 'Ü' || c == 'ü')
        {
            GraphicsPath gpRef = new GraphicsPath();
            gpRef.AddString("H", ff, style, emSize, new PointF(0, 0), sf);
            RectangleF bRef = gpRef.GetBounds();
            float refH = bRef.Height > 0 ? bRef.Height : emSize * 0.72f;
            float refTop = bRef.Top;
            float refBottom = bRef.Bottom;

            GraphicsPath gpU = new GraphicsPath();
            gpU.AddString("U", ff, style, emSize, new PointF(0, 0), sf);
            gpU.Flatten(null, 0.20f);

            RectangleF bU = gpU.GetBounds();
            float dotH = refH * 0.22f;
            float bodyTop = refTop + dotH * 0.65f;
            float scaleY = (refBottom - bodyTop) / (refBottom - bU.Top);

            PointF[] pts = gpU.PathPoints;
            List<PointF> scaledPts = new List<PointF>();
            foreach (var p in pts)
            {
                float ny = refBottom - (refBottom - p.Y) * scaleY;
                scaledPts.Add(new PointF(p.X, ny));
            }

            float minX = bU.Left;
            float maxX = bU.Right;
            float stemW = bU.Width * 0.24f;
            float cxL = minX + stemW * 0.5f;
            float cxR = maxX - stemW * 0.5f;

            float dotD = stemW * 1.45f;
            float rx = dotD * 0.5f;
            float ry = (bodyTop - refTop);

            List<PointF> poly = new List<PointF>();
            for (int i = 0; i < scaledPts.Count; i++)
            {
                PointF p = scaledPts[i];
                PointF next = scaledPts[(i + 1) % scaledPts.Count];

                bool isLeftTop = (Math.Abs(p.Y - bodyTop) < 3.0f && Math.Abs(next.Y - bodyTop) < 3.0f &&
                                  p.X <= cxL + stemW * 0.8f && next.X <= cxL + stemW * 0.8f);

                bool isRightTop = (Math.Abs(p.Y - bodyTop) < 3.0f && Math.Abs(next.Y - bodyTop) < 3.0f &&
                                   p.X >= cxR - stemW * 0.8f && next.X >= cxR - stemW * 0.8f);

                if (isLeftTop)
                {
                    float startX = p.X;
                    float endX = next.X;
                    int arcSteps = 12;
                    for (int s = 0; s <= arcSteps; s++)
                    {
                        double t = (double)s / arcSteps;
                        double angle = Math.PI - t * Math.PI;
                        if (startX > endX) angle = t * Math.PI;

                        float kx = cxL + (float)(rx * Math.Cos(angle));
                        float ky = bodyTop - (float)(ry * Math.Sin(angle));
                        poly.Add(new PointF(kx, ky));
                    }
                }
                else if (isRightTop)
                {
                    float startX = p.X;
                    float endX = next.X;
                    int arcSteps = 12;
                    for (int s = 0; s <= arcSteps; s++)
                    {
                        double t = (double)s / arcSteps;
                        double angle = Math.PI - t * Math.PI;
                        if (startX > endX) angle = t * Math.PI;

                        float kx = cxR + (float)(rx * Math.Cos(angle));
                        float ky = bodyTop - (float)(ry * Math.Sin(angle));
                        poly.Add(new PointF(kx, ky));
                    }
                }
                else
                {
                    poly.Add(p);
                }
            }

            gp.AddPolygon(poly.ToArray());
            return gp;
        }

        // 5. Ş glifi: S gövdesine bağlı, alt bant sınırını delmeyen kompakt kuyruklu Ş
        if (c == 'Ş' || c == 'ş')
        {
            GraphicsPath gpS = new GraphicsPath();
            gpS.AddString("S", ff, style, emSize, new PointF(0, 0), sf);
            gpS.Flatten(null, 0.20f);
            RectangleF bS = gpS.GetBounds();

            gp.AddPath(gpS, false);

            float cx = bS.Left + bS.Width * 0.52f;
            float cy = bS.Bottom - 1.5f;

            PointF[] cedilla = new PointF[] {
                new PointF(cx - 3.5f, cy),
                new PointF(cx + 3.5f, cy),
                new PointF(cx + 2.0f, cy + 5.0f),
                new PointF(cx - 1.0f, cy + 6.0f),
                new PointF(cx - 3.0f, cy + 4.5f)
            };
            gp.AddPolygon(cedilla);
            FitPathHeightToBaseChar(gp, 'S', ff, style, emSize, sf);
            return gp;
        }

        // 6. Ç glifi: C gövdesine bağlı, alt bant sınırını delmeyen kompakt kuyruklu Ç
        if (c == 'Ç' || c == 'ç')
        {
            GraphicsPath gpC = new GraphicsPath();
            gpC.AddString("C", ff, style, emSize, new PointF(0, 0), sf);
            gpC.Flatten(null, 0.20f);
            RectangleF bC = gpC.GetBounds();

            gp.AddPath(gpC, false);

            float cx = bC.Left + bC.Width * 0.50f;
            float cy = bC.Bottom - 1.5f;

            PointF[] cedilla = new PointF[] {
                new PointF(cx - 3.5f, cy),
                new PointF(cx + 3.5f, cy),
                new PointF(cx + 2.0f, cy + 5.0f),
                new PointF(cx - 1.0f, cy + 6.0f),
                new PointF(cx - 3.0f, cy + 4.5f)
            };
            gp.AddPolygon(cedilla);
            FitPathHeightToBaseChar(gp, 'C', ff, style, emSize, sf);
            return gp;
        }

        gp.AddString(c.ToString(), ff, style, emSize, new PointF(0, 0), sf);
        return gp;
    }

    // Konturdan çakışık ve doğrusal (collinear) noktaları temizler.
    // Earcut bu noktaları atladığı için kapak üçgenlemesi ile yan duvar döngüsü
    // uyuşmaz ve mesh'te açık kenarlar (su geçirmezlik hatası) oluşur.
    
    // Düz kenarları kavisli silindire sarmak için ara nokta ekleyici (Subdivision)
    private static List<PointF> SubdivideContour(List<PointF> pts, double maxSegmentLenLocal)
    {
        if (pts == null || pts.Count < 2) return pts;
        List<PointF> result = new List<PointF>();
        for (int i = 0; i < pts.Count; i++)
        {
            PointF p1 = pts[i];
            PointF p2 = pts[(i + 1) % pts.Count];
            result.Add(p1);

            double dx = p2.X - p1.X;
            double dy = p2.Y - p1.Y;
            double dist = Math.Sqrt(dx * dx + dy * dy);

            if (dist > maxSegmentLenLocal)
            {
                int numSubdivisions = (int)Math.Ceiling(dist / maxSegmentLenLocal);
                for (int k = 1; k < numSubdivisions; k++)
                {
                    double t = (double)k / numSubdivisions;
                    result.Add(new PointF((float)(p1.X + t * dx), (float)(p1.Y + t * dy)));
                }
            }
        }
        return result;
    }

private static List<PointF> CleanContour(List<PointF> pts, double tol)
    {
        if (pts == null) return new List<PointF>();
        if (pts.Count < 3) return new List<PointF>(pts);
        if (tol < 1e-9) tol = 1e-9;

        List<PointF> p = new List<PointF>(pts.Count);
        for (int i = 0; i < pts.Count; i++)
        {
            PointF c = pts[i];
            if (p.Count > 0)
            {
                PointF last = p[p.Count - 1];
                if (Math.Abs(c.X - last.X) <= tol && Math.Abs(c.Y - last.Y) <= tol) continue;
            }
            p.Add(c);
        }
        while (p.Count > 1)
        {
            PointF a = p[0];
            PointF b = p[p.Count - 1];
            if (Math.Abs(a.X - b.X) <= tol && Math.Abs(a.Y - b.Y) <= tol) p.RemoveAt(p.Count - 1);
            else break;
        }
        if (p.Count < 3) return p;

        bool changed = true;
        while (changed && p.Count > 3)
        {
            changed = false;
            int n = p.Count;
            for (int i = 0; i < n; i++)
            {
                PointF prev = p[(i - 1 + n) % n];
                PointF cur = p[i];
                PointF next = p[(i + 1) % n];

                double ax = cur.X - prev.X, ay = cur.Y - prev.Y;
                double bx = next.X - cur.X, by = next.Y - cur.Y;
                double lenA = Math.Sqrt(ax * ax + ay * ay);
                double lenB = Math.Sqrt(bx * bx + by * by);
                if (lenA <= tol || lenB <= tol) { p.RemoveAt(i); changed = true; break; }

                double perp = Math.Abs(ax * by - ay * bx) / lenA;
                double dot = ax * bx + ay * by;
                if (perp <= tol && dot > 0) { p.RemoveAt(i); changed = true; break; }
            }
        }
        return p;
    }

    // Glif konturlarını (dış + delikler) Earcut için hazırlar.
    // Dış kontur saat yönünün tersine (CCW), delikler saat yönüne (CW) zorlanır.
    
    // ==========================================
    // ==========================================
    // USE-SURFACE: GERÇEK ŞABLON YÜZEYİ ÖRNEKLEME VE MESH YARDIMCILARI
    // ==========================================
    // ==========================================
    // ÇİFT RENK GÖVDE (OrcaSlicer paint_color)
    // ==========================================
    /// <summary>
    /// Gövdeyi tek parça ve su geçirmez tutarak üçgenlerini tam orta yükseklikte (ör. 9 mm gövdede 4.5 mm)
    /// böler; her üçgen bütünüyle ya alttadır ya üstte. Alt yarı boyasız (parça extruder'ı = R1),
    /// üst yarı extruder 2 (R2) olarak boyanır. Sınır tam olarak orta düzlemdedir.
    /// </summary>
    public static SolidMesh BuildTwoColorBody(SolidMesh ring, out List<string> paint, string upperPaintCode = "8")
    {
        paint = new List<string>();
        SolidMesh m = new SolidMesh();
        if (ring == null || ring.Vertices.Count == 0) return m;

        double minZ = double.MaxValue, maxZ = double.MinValue;
        foreach (var v in ring.Vertices) { m.AddVertex(v.x, v.y, v.z); if (v.z < minZ) minZ = v.z; if (v.z > maxZ) maxZ = v.z; }
        double zc = (minZ + maxZ) * 0.5;
        const double eps = 1e-6;

        Dictionary<long, int> cutCache = new Dictionary<long, int>();
        Func<int, int, int> cut = (ia, ib) =>
        {
            long key = ia < ib ? (((long)ia << 32) | (uint)ib) : (((long)ib << 32) | (uint)ia);
            int idx;
            if (cutCache.TryGetValue(key, out idx)) return idx;
            Vec3 A = ring.Vertices[ia], B = ring.Vertices[ib];
            double t = (zc - A.z) / (B.z - A.z);
            idx = m.AddVertex(A.x + (B.x - A.x) * t, A.y + (B.y - A.y) * t, zc);
            cutCache[key] = idx;
            return idx;
        };
        Func<int, int> side = vi =>
        {
            double z = ring.Vertices[vi].z;
            return z > zc + eps ? 1 : (z < zc - eps ? -1 : 0);
        };
        List<string> pl = paint;
        Action<int, int, int, int> emit = (a1, b1, c1, sd) =>
        {
            m.AddTriangle(a1, b1, c1);
            pl.Add(sd > 0 ? upperPaintCode : "");      // upperPaintCode = üst yarı extruder boyası; boş = parçanın extruder'ı
        };

        foreach (Tri t in ring.Triangles)
        {
            int[] v = { t.v1, t.v2, t.v3 };
            int[] sg = { side(v[0]), side(v[1]), side(v[2]) };
            bool hasUp = sg[0] > 0 || sg[1] > 0 || sg[2] > 0;
            bool hasDown = sg[0] < 0 || sg[1] < 0 || sg[2] < 0;
            if (!(hasUp && hasDown))
            {
                emit(v[0], v[1], v[2], hasUp ? 1 : -1);
                continue;
            }
            // Döndürerek (yön korunur) ilk köşeyi seç
            int zeroAt = Array.IndexOf(sg, 0);
            if (zeroAt >= 0)
            {
                // Bir köşe düzlemde, diğer ikisi zıt taraflarda: karşı kenardan böl
                int a0 = v[zeroAt], b0 = v[(zeroAt + 1) % 3], c0 = v[(zeroAt + 2) % 3];
                int sb = sg[(zeroAt + 1) % 3], sc = sg[(zeroAt + 2) % 3];
                int pidx = cut(b0, c0);
                emit(a0, b0, pidx, sb);
                emit(a0, pidx, c0, sc);
            }
            else
            {
                // Tek başına kalan köşe (diğer ikisi karşı tarafta)
                int lone = (sg[0] != sg[1] && sg[0] != sg[2]) ? 0 : ((sg[1] != sg[0] && sg[1] != sg[2]) ? 1 : 2);
                int a0 = v[lone], b0 = v[(lone + 1) % 3], c0 = v[(lone + 2) % 3];
                int sa = sg[lone], so = -sa;
                int pidx = cut(a0, b0), qidx = cut(a0, c0);
                emit(a0, pidx, qidx, sa);
                emit(pidx, b0, c0, so);
                emit(pidx, c0, qidx, so);
            }
        }
        return m;
    }

    public static void WriteRingObject(StreamWriter sw, int objectId, SolidMesh ring, List<string> paint)
    {
        sw.WriteLine(string.Format("  <object id=\"{0}\" type=\"model\">", objectId));
        sw.WriteLine("   <mesh>");
        sw.WriteLine("    <vertices>");
        foreach (var v in ring.Vertices)
            sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "     <vertex x=\"{0:F6}\" y=\"{1:F6}\" z=\"{2:F6}\"/>", v.x, v.y, v.z));
        sw.WriteLine("    </vertices>");
        sw.WriteLine("    <triangles>");
        for (int i = 0; i < ring.Triangles.Count; i++)
        {
            Tri t = ring.Triangles[i];
            string pc = (paint != null && i < paint.Count) ? paint[i] : "";
            if (string.IsNullOrEmpty(pc))
                sw.WriteLine(string.Format("     <triangle v1=\"{0}\" v2=\"{1}\" v3=\"{2}\"/>", t.v1, t.v2, t.v3));
            else
                sw.WriteLine(string.Format("     <triangle v1=\"{0}\" v2=\"{1}\" v3=\"{2}\" paint_color=\"{3}\"/>", t.v1, t.v2, t.v3, pc));
        }
        sw.WriteLine("    </triangles>");
        sw.WriteLine("   </mesh>");
        sw.WriteLine("  </object>");
    }

    public static SolidMesh ParseMeshFromModelXml(string modelXmlContent)
    {
        SolidMesh mesh = new SolidMesh();
        XmlDocument doc = new XmlDocument();
        doc.LoadXml(modelXmlContent);
        XmlNamespaceManager nsmgr = new XmlNamespaceManager(doc.NameTable);
        nsmgr.AddNamespace("m", "http://schemas.microsoft.com/3dmanufacturing/core/2015/02");

        XmlNodeList vNodes = doc.SelectNodes("//m:mesh/m:vertices/m:vertex", nsmgr);
        foreach (XmlNode n in vNodes)
        {
            double x = double.Parse(n.Attributes["x"].Value, CultureInfo.InvariantCulture);
            double y = double.Parse(n.Attributes["y"].Value, CultureInfo.InvariantCulture);
            double z = double.Parse(n.Attributes["z"].Value, CultureInfo.InvariantCulture);
            mesh.AddVertex(x, y, z);
        }

        XmlNodeList tNodes = doc.SelectNodes("//m:mesh/m:triangles/m:triangle", nsmgr);
        foreach (XmlNode n in tNodes)
        {
            int v1 = int.Parse(n.Attributes["v1"].Value);
            int v2 = int.Parse(n.Attributes["v2"].Value);
            int v3 = int.Parse(n.Attributes["v3"].Value);
            mesh.AddTriangle(v1, v2, v3);
        }
        return mesh;
    }

    /// <summary>
    /// BOS_KLIPS_9MM kilit bölgesinde (kanca ucu, karşılık ucu ve erkek topuz) lokal geçme toleransını artırır.
    /// Yazı/menteşe bölgelerine ve mesh bütünlüğüne (OpenEdges == 0) dokunmaz.
    /// </summary>
    public static int RelaxClipLockGeometry(SolidMesh mesh, double factor = 1.0)
    {
        if (mesh == null || factor <= 0.0) return 0;
        int moved = 0;
        for (int i = 0; i < mesh.Vertices.Count; i++)
        {
            Vec3 v = mesh.Vertices[i];
            double x = v.x, y = v.y;
            double dx = 0.0, dy = 0.0;
            if (x >= 4.00 && x <= 4.55 && y >= 4.18 && y <= 4.82)
            {
                double w = Math.Max(0.0, Math.Min(1.0, (4.55 - x) / 0.48));
                dx += 0.06 * w * factor;
            }
            if (x >= 3.48 && x <= 3.82 && y >= 4.10 && y <= 5.05)
            {
                double w = Math.Max(0.0, Math.Min(1.0, (x - 3.48) / 0.32));
                dx -= 0.06 * w * factor;
            }
            if (x >= 2.65 && x <= 3.40 && y >= 2.75 && y <= 3.25)
            {
                double w = Math.Max(0.0, Math.Min(1.0, (y - 2.75) / 0.42));
                dy -= 0.06 * w * factor;
            }
            if (dx != 0.0 || dy != 0.0)
            {
                mesh.Vertices[i] = new Vec3(x + dx, y + dy, v.z);
                moved++;
            }
        }
        return moved;
    }

    public class RingSurfaceSampler
    {
        private readonly SolidMesh _mesh;
        private readonly double _cx;
        private readonly double _cy;
        private readonly double _minZ;
        private readonly double _maxZ;
        private readonly List<int>[] _angleBuckets;
        private readonly double[] _triMinZ;
        private readonly double[] _triMaxZ;

        public double MinZ { get { return _minZ; } }
        public double MaxZ { get { return _maxZ; } }

        public RingSurfaceSampler(SolidMesh ringMesh, double cx, double cy)
        {
            _mesh = ringMesh;
            _cx = cx;
            _cy = cy;
            _angleBuckets = new List<int>[360];
            for (int i = 0; i < 360; i++) _angleBuckets[i] = new List<int>();

            double minZ = double.MaxValue, maxZ = double.MinValue;
            foreach (var v in ringMesh.Vertices)
            {
                if (v.z < minZ) minZ = v.z;
                if (v.z > maxZ) maxZ = v.z;
            }
            _minZ = minZ < maxZ ? minZ : -4.5;
            _maxZ = maxZ > minZ ? maxZ : 4.5;

            int triCount = ringMesh.Triangles.Count;
            _triMinZ = new double[triCount];
            _triMaxZ = new double[triCount];

            for (int ti = 0; ti < triCount; ti++)
            {
                Tri t = ringMesh.Triangles[ti];
                Vec3 a = ringMesh.Vertices[t.v1];
                Vec3 b = ringMesh.Vertices[t.v2];
                Vec3 c = ringMesh.Vertices[t.v3];

                double tzMin = Math.Min(a.z, Math.Min(b.z, c.z));
                double tzMax = Math.Max(a.z, Math.Max(b.z, c.z));
                _triMinZ[ti] = tzMin;
                _triMaxZ[ti] = tzMax;

                // Tam yatay kapak üçgenlerini dış duvar taramasından ele
                if (Math.Abs(tzMax - tzMin) < 1e-6) continue;

                double a1 = Math.Atan2(a.y - cy, a.x - cx) * 180.0 / Math.PI;
                double a2 = Math.Atan2(b.y - cy, b.x - cx) * 180.0 / Math.PI;
                double a3 = Math.Atan2(c.y - cy, c.x - cx) * 180.0 / Math.PI;
                a1 = ((a1 % 360.0) + 360.0) % 360.0;
                a2 = ((a2 % 360.0) + 360.0) % 360.0;
                a3 = ((a3 % 360.0) + 360.0) % 360.0;

                // Unwrap a2, a3 relative to a1
                double d2 = ((a2 - a1 + 540.0) % 360.0) - 180.0;
                double d3 = ((a3 - a1 + 540.0) % 360.0) - 180.0;
                double lo = a1 + Math.Min(0.0, Math.Min(d2, d3)) - 2.0;
                double hi = a1 + Math.Max(0.0, Math.Max(d2, d3)) + 2.0;

                int iLo = (int)Math.Floor(lo);
                int iHi = (int)Math.Ceiling(hi);
                if (iHi - iLo > 180)
                {
                    for (int k = 0; k < 360; k++) _angleBuckets[k].Add(ti);
                }
                else
                {
                    for (int k = iLo; k <= iHi; k++)
                    {
                        int bk = ((k % 360) + 360) % 360;
                        _angleBuckets[bk].Add(ti);
                    }
                }
            }
        }

        public double SampleRadius(double thetaRad, double zLocal, double fallbackR)
        {
            double zClamp = Math.Max(_minZ + 1e-4, Math.Min(_maxZ - 1e-4, zLocal));
            double deg = ((thetaRad * 180.0 / Math.PI) % 360.0 + 360.0) % 360.0;
            int bucket = ((int)Math.Floor(deg)) % 360;

            double ux = Math.Cos(thetaRad);
            double uy = Math.Sin(thetaRad);

            double bestT = RayBucketMaxT(bucket, ux, uy, zClamp);
            if (bestT <= 0.0)
            {
                // Nadir sınır geçişleri için ufak Z ofseti dene
                bestT = RayBucketMaxT(bucket, ux, uy, Math.Min(_maxZ - 1e-4, zClamp + 0.002));
                if (bestT <= 0.0)
                    bestT = RayBucketMaxT(bucket, ux, uy, Math.Max(_minZ + 1e-4, zClamp - 0.002));
            }
            return (bestT > 0.5) ? bestT : fallbackR;
        }

        private double RayBucketMaxT(int bucket, double ux, double uy, double pz)
        {
            List<int> list = _angleBuckets[bucket];
            double maxT = -1.0;
            const double uvTol = 1e-4;

            for (int i = 0; i < list.Count; i++)
            {
                int ti = list[i];
                if (pz < _triMinZ[ti] - 1e-4 || pz > _triMaxZ[ti] + 1e-4) continue;

                Tri tr = _mesh.Triangles[ti];
                Vec3 v0 = _mesh.Vertices[tr.v1];
                Vec3 v1 = _mesh.Vertices[tr.v2];
                Vec3 v2 = _mesh.Vertices[tr.v3];

                double e1x = v1.x - v0.x, e1y = v1.y - v0.y, e1z = v1.z - v0.z;
                double e2x = v2.x - v0.x, e2y = v2.y - v0.y, e2z = v2.z - v0.z;

                // h = D x e2, where D = (ux, uy, 0)
                double hx = uy * e2z;
                double hy = -ux * e2z;
                double hz = ux * e2y - uy * e2x;

                double a = e1x * hx + e1y * hy + e1z * hz;
                if (Math.Abs(a) < 1e-10) continue;

                double f = 1.0 / a;
                double sx = _cx - v0.x, sy = _cy - v0.y, sz = pz - v0.z;
                double u = f * (sx * hx + sy * hy + sz * hz);
                if (u < -uvTol || u > 1.0 + uvTol) continue;

                double qx = sy * e1z - sz * e1y;
                double qy = sz * e1x - sx * e1z;
                double qz = sx * e1y - sy * e1x;
                double v = f * (ux * qx + uy * qy);
                if (v < -uvTol || (u + v) > 1.0 + uvTol) continue;

                double t = f * (e2x * qx + e2y * qy + e2z * qz);
                if (t > maxT) maxT = t;
            }
            return maxT;
        }
    }

    // ==========================================
    // PER-GLYPH 2D MESH SUBDIVISION (SUB-MICRON <= 0.15 MM CONFORMAL WRAP)
    // ==========================================
    // Earcut sonrası tüm uzun kenarları (hem sınır hem iç üçgenleri) çok geçişli
    // 1-to-4 bölme ile Dünya biriminde <= 0.15 mm altına indirger.
    // Kiriş sapmasını ~0.30 mm'den < 0.0005 mm (yarım mikron) seviyesine çeker.
    private static List<List<PointF>> BuildCleanGlyphContoursWpf(GraphicsPath gp, double effBoldnessLocal)
    {
        List<List<PointF>> result = new List<List<PointF>>();
        if (gp == null || gp.PointCount < 3) return result;

        PointF[] pts = gp.PathPoints;
        byte[] types = gp.PathTypes;
        if (pts == null || pts.Length < 3) return result;

        System.Windows.Media.StreamGeometry sg = new System.Windows.Media.StreamGeometry();
        sg.FillRule = System.Windows.Media.FillRule.Nonzero;
        using (var ctx = sg.Open())
        {
            bool inFig = false;
            for (int i = 0; i < pts.Length; i++)
            {
                byte t = (byte)(types[i] & 0x07);
                var wp = new System.Windows.Point(pts[i].X, pts[i].Y);
                if (t == 0)
                {
                    ctx.BeginFigure(wp, true, true);
                    inFig = true;
                }
                else if (inFig)
                {
                    ctx.LineTo(wp, true, false);
                }
            }
        }
        sg.Freeze();

        System.Windows.Media.PathGeometry united = System.Windows.Media.Geometry.Combine(
            sg,
            System.Windows.Media.Geometry.Empty,
            System.Windows.Media.GeometryCombineMode.Union,
            null, 0.05, System.Windows.Media.ToleranceType.Absolute);

        if (effBoldnessLocal > 1e-4)
        {
            var pen = new System.Windows.Media.Pen(System.Windows.Media.Brushes.Black, effBoldnessLocal * 2.0);
            pen.LineJoin = System.Windows.Media.PenLineJoin.Round;
            pen.StartLineCap = System.Windows.Media.PenLineCap.Round;
            pen.EndLineCap = System.Windows.Media.PenLineCap.Round;
            var widened = united.GetWidenedPathGeometry(pen, 0.05, System.Windows.Media.ToleranceType.Absolute);
            united = System.Windows.Media.Geometry.Combine(
                united, widened,
                System.Windows.Media.GeometryCombineMode.Union,
                null, 0.05, System.Windows.Media.ToleranceType.Absolute);
        }

        System.Windows.Media.PathGeometry flat = united.GetFlattenedPathGeometry(0.10, System.Windows.Media.ToleranceType.Absolute);
        foreach (var fig in flat.Figures)
        {
            List<PointF> poly = new List<PointF>();
            poly.Add(new PointF((float)fig.StartPoint.X, (float)fig.StartPoint.Y));
            foreach (var seg in fig.Segments)
            {
                var pls = seg as System.Windows.Media.PolyLineSegment;
                if (pls != null)
                {
                    foreach (var p in pls.Points) poly.Add(new PointF((float)p.X, (float)p.Y));
                }
                else
                {
                    var ls = seg as System.Windows.Media.LineSegment;
                    if (ls != null) poly.Add(new PointF((float)ls.Point.X, (float)ls.Point.Y));
                }
            }

            List<PointF> cleaned = CleanContour(poly, 1e-3);
            if (cleaned.Count >= 3 && Math.Abs(PolygonArea(cleaned)) > 1e-4)
                result.Add(cleaned);
        }
        return result;
    }

    private static void SplitNonManifoldPinchVertices2D(List<double> pts, List<int> tris)
    {
        if (pts == null || tris == null || tris.Count < 3) return;
        int nVerts = pts.Count / 2;
        int nTris = tris.Count / 3;
        List<int>[] inc = new List<int>[nVerts];
        for (int ti = 0; ti < nTris; ti++)
        {
            for (int k = 0; k < 3; k++)
            {
                int v = tris[ti * 3 + k];
                if (inc[v] == null) inc[v] = new List<int>();
                inc[v].Add(ti);
            }
        }

        for (int v = 0; v < nVerts; v++)
        {
            var vTris = inc[v];
            if (vTris == null || vTris.Count <= 1) continue;

            // v çevresindeki üçgenleri ortak kenar üzerinden bileşenlere (fan) ayır
            bool[] visited = new bool[vTris.Count];
            List<List<int>> comps = new List<List<int>>();

            for (int start = 0; start < vTris.Count; start++)
            {
                if (visited[start]) continue;
                List<int> comp = new List<int>();
                Queue<int> q = new Queue<int>();
                visited[start] = true;
                q.Enqueue(start);

                while (q.Count > 0)
                {
                    int curIdx = q.Dequeue();
                    int tA = vTris[curIdx];
                    comp.Add(tA);

                    int a1 = tris[tA * 3], a2 = tris[tA * 3 + 1], a3 = tris[tA * 3 + 2];
                    int oa1 = (a1 == v) ? a2 : (a2 == v ? a3 : a1);
                    int oa2 = (a1 == v) ? a3 : (a2 == v ? a1 : a2);

                    for (int nxt = 0; nxt < vTris.Count; nxt++)
                    {
                        if (visited[nxt]) continue;
                        int tB = vTris[nxt];
                        int b1 = tris[tB * 3], b2 = tris[tB * 3 + 1], b3 = tris[tB * 3 + 2];
                        if (b1 == oa1 || b2 == oa1 || b3 == oa1 || b1 == oa2 || b2 == oa2 || b3 == oa2)
                        {
                            visited[nxt] = true;
                            q.Enqueue(nxt);
                        }
                    }
                }
                comps.Add(comp);
            }

            if (comps.Count <= 1) continue;

            double vx = pts[v * 2], vy = pts[v * 2 + 1];
            for (int cIdx = 1; cIdx < comps.Count; cIdx++)
            {
                double sx = 0, sy = 0;
                int cnt = 0;
                foreach (int ti in comps[cIdx])
                {
                    for (int k = 0; k < 3; k++)
                    {
                        int u = tris[ti * 3 + k];
                        if (u != v) { sx += pts[u * 2]; sy += pts[u * 2 + 1]; cnt++; }
                    }
                }
                double dx = cnt > 0 ? (sx / cnt - vx) : 1.0;
                double dy = cnt > 0 ? (sy / cnt - vy) : 0.0;
                double dlen = Math.Sqrt(dx * dx + dy * dy);
                double nx = vx + (dlen > 1e-9 ? (dx / dlen) * 1e-3 : 1e-3);
                double ny = vy + (dlen > 1e-9 ? (dy / dlen) * 1e-3 : 0.0);

                int newV = pts.Count / 2;
                pts.Add(nx);
                pts.Add(ny);
                foreach (int ti in comps[cIdx])
                {
                    for (int k = 0; k < 3; k++)
                        if (tris[ti * 3 + k] == v) tris[ti * 3 + k] = newV;
                }
            }
        }
    }

    private static void SubdivideGlyphMesh2D(List<double> pts, ref List<int> tris,
                                             double maxEdgeULocal, double maxEdgeVLocal)
    {
        if (pts == null || tris == null || pts.Count < 6 || tris.Count < 3) return;
        if (maxEdgeULocal < 1e-5) maxEdgeULocal = 1.0;
        if (maxEdgeVLocal < 1e-5) maxEdgeVLocal = 1.0;

        int maxVertsBudget = Math.Max(4000, (pts.Count / 2) + 8000);
        const int maxPasses = 12;

        for (int pass = 0; pass < maxPasses; pass++)
        {
            if ((pts.Count / 2) >= maxVertsBudget) break;

            Dictionary<long, int> edgeMid = new Dictionary<long, int>();
            Func<int, int, long> edgeKey = (i1, i2) =>
            {
                int lo = i1 < i2 ? i1 : i2;
                int hi = i1 < i2 ? i2 : i1;
                return ((long)lo << 32) | (uint)hi;
            };

            // 1. Bu geçişte maxEdge sınırını aşan TÜM kenarları bul ve böl
            for (int t = 0; t < tris.Count; t += 3)
            {
                for (int k = 0; k < 3; k++)
                {
                    int i1 = tris[t + k];
                    int i2 = tris[t + ((k + 1) % 3)];
                    long ek = edgeKey(i1, i2);
                    if (edgeMid.ContainsKey(ek)) continue;

                    double dx = (pts[i2 * 2] - pts[i1 * 2]) / maxEdgeULocal;
                    double dy = (pts[i2 * 2 + 1] - pts[i1 * 2 + 1]) / maxEdgeVLocal;
                    if ((dx * dx + dy * dy) > 1.0)
                    {
                        double mx = (pts[i1 * 2] + pts[i2 * 2]) * 0.5;
                        double my = (pts[i1 * 2 + 1] + pts[i2 * 2 + 1]) * 0.5;
                        int midIdx = pts.Count / 2;
                        pts.Add(mx);
                        pts.Add(my);
                        edgeMid[ek] = midIdx;
                        if ((pts.Count / 2) >= maxVertsBudget) break;
                    }
                }
                if ((pts.Count / 2) >= maxVertsBudget) break;
            }

            if (edgeMid.Count == 0) break;

            // 2. Her üçgeni 0, 1, 2 veya 3 bölünmüş kenara göre yön koruyarak (CCW) alt üçgenlere ayır
            List<int> newTris = new List<int>(tris.Count * 2);
            for (int t = 0; t < tris.Count; t += 3)
            {
                int a = tris[t], b = tris[t + 1], c = tris[t + 2];
                int mAB, mBC, mCA;
                bool sAB = edgeMid.TryGetValue(edgeKey(a, b), out mAB);
                bool sBC = edgeMid.TryGetValue(edgeKey(b, c), out mBC);
                bool sCA = edgeMid.TryGetValue(edgeKey(c, a), out mCA);

                int splitCount = (sAB ? 1 : 0) + (sBC ? 1 : 0) + (sCA ? 1 : 0);
                if (splitCount == 0)
                {
                    newTris.Add(a); newTris.Add(b); newTris.Add(c);
                }
                else if (splitCount == 3)
                {
                    newTris.Add(a);   newTris.Add(mAB); newTris.Add(mCA);
                    newTris.Add(mAB); newTris.Add(b);   newTris.Add(mBC);
                    newTris.Add(mCA); newTris.Add(mBC); newTris.Add(c);
                    newTris.Add(mAB); newTris.Add(mBC); newTris.Add(mCA);
                }
                else if (splitCount == 1)
                {
                    // Bölünen kenarı (u, v), karşı tepeyi w olarak hizala: (w, u, v) CCW
                    int w, u, v, mUV;
                    if (sAB) { w = c; u = a; v = b; mUV = mAB; }
                    else if (sBC) { w = a; u = b; v = c; mUV = mBC; }
                    else { w = b; u = c; v = a; mUV = mCA; }

                    newTris.Add(w); newTris.Add(u);   newTris.Add(mUV);
                    newTris.Add(w); newTris.Add(mUV); newTris.Add(v);
                }
                else // splitCount == 2
                {
                    // Bölünmeyen kenar (u, v), ortak tepe w olsun: (w, u, v) CCW; mWU ve mWV bölünmüş
                    int w, u, v, mWU, mWV;
                    if (!sBC) { w = a; u = b; v = c; mWU = mAB; mWV = mCA; }
                    else if (!sCA) { w = b; u = c; v = a; mWU = mBC; mWV = mAB; }
                    else { w = c; u = a; v = b; mWU = mCA; mWV = mBC; }

                    newTris.Add(w); newTris.Add(mWU); newTris.Add(mWV);
                    // Dörtgen (mWU, u, v, mWV) için kısa köşegeni seç
                    double d1x = (pts[v * 2] - pts[mWU * 2]) / maxEdgeULocal;
                    double d1y = (pts[v * 2 + 1] - pts[mWU * 2 + 1]) / maxEdgeVLocal;
                    double d2x = (pts[mWV * 2] - pts[u * 2]) / maxEdgeULocal;
                    double d2y = (pts[mWV * 2 + 1] - pts[u * 2 + 1]) / maxEdgeVLocal;
                    if ((d1x * d1x + d1y * d1y) <= (d2x * d2x + d2y * d2y))
                    {
                        newTris.Add(mWU); newTris.Add(u); newTris.Add(v);
                        newTris.Add(mWU); newTris.Add(v); newTris.Add(mWV);
                    }
                    else
                    {
                        newTris.Add(mWU); newTris.Add(u); newTris.Add(mWV);
                        newTris.Add(u);   newTris.Add(v); newTris.Add(mWV);
                    }
                }
            }
            tris = newTris;
        }
    }

    private static void TriangulateGlyphContours(List<PointF> outer, List<List<PointF>> holes,
        out List<double> data, out List<int> tri)
    {
        if (PolygonArea(outer) < 0) outer.Reverse();

        data = new List<double>();
        List<int> holeIndices = new List<int>();

        foreach (var p in outer) { data.Add(p.X); data.Add(p.Y); }
        foreach (var h in holes)
        {
            if (PolygonArea(h) > 0) h.Reverse();
            holeIndices.Add(data.Count / 2);
            foreach (var p in h) { data.Add(p.X); data.Add(p.Y); }
        }

        List<int> rawTri = Earcut.Triangulate(data, holeIndices, 2);
        tri = new List<int>(rawTri.Count);

        // Tüm üçgenleri doğrula: sıfır alanlı / dejenere üçgenleri at ve kesin CCW (area > 0) yap
        for (int i = 0; i < rawTri.Count; i += 3)
        {
            int i0 = rawTri[i], i1 = rawTri[i + 1], i2 = rawTri[i + 2];
            if (i0 == i1 || i1 == i2 || i2 == i0) continue;
            double x0 = data[i0 * 2], y0 = data[i0 * 2 + 1];
            double x1 = data[i1 * 2], y1 = data[i1 * 2 + 1];
            double x2 = data[i2 * 2], y2 = data[i2 * 2 + 1];
            double area2 = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
            if (Math.Abs(area2) < 1e-10) continue;
            if (area2 > 0)
            {
                tri.Add(i0); tri.Add(i1); tri.Add(i2);
            }
            else
            {
                tri.Add(i0); tri.Add(i2); tri.Add(i1);
            }
        }
    }

    public static SolidMesh GenerateDistributedCylindricalText(string text, string fontName, double targetHeightWorld,
        double centerZLocal, double centerAngleDeg, double embedDepth, double embossHeight, double zScale,
        double charGapWorld, double targetSpanDeg = 0, double boldnessWorld = 0.0, double maxAllowedSpanDeg = 252.0,
        double verticalStretch = 1.0, bool isCircularRing = false, double circularRadiusLocal = 4.50,
        double rootChamferWorld = 0.0, bool useTurkishFix = true, RingSurfaceSampler surfaceSampler = null,
        double overhangChamferDeg = -1.0, bool autoSpread = false, double maxAllowedBandMm = -1.0)
    {
        if (overhangChamferDeg < 0.0) overhangChamferDeg = DefaultOverhangChamferDeg;
        SolidMesh mesh = new SolidMesh();
        if (string.IsNullOrEmpty(text)) return mesh;

        if (string.IsNullOrEmpty(fontName)) fontName = "Trebuchet MS";
        FontFamily ff = FontManager.GetFontFamily(fontName);

        int style = (int)FontStyle.Bold;
        if (!ff.IsStyleAvailable(FontStyle.Bold)) style = (int)FontStyle.Regular;
        float emSize = 100.0f;
        StringFormat sf = StringFormat.GenericTypographic;

        GraphicsPath refGp = new GraphicsPath();
        refGp.AddString("H", ff, style, emSize, new PointF(0, 0), sf);
        refGp.Flatten(null, 0.20f);
        RectangleF refBounds = refGp.GetBounds();
        double refGlyphH = refBounds.Height > 0 ? refBounds.Height : 70.0;

        // 1. Karakterleri topla ve gerçek sınır kutusunu hesapla
        List<char> glyphChars = new List<char>();
        List<GraphicsPath> charGps = new List<GraphicsPath>();
        List<RectangleF> charBounds = new List<RectangleF>();

        float textMinY = float.MaxValue;
        float textMaxY = float.MinValue;

        for (int i = 0; i < text.Length; i++)
        {
            char c = text[i];
            if (c == ' ') continue;

            GraphicsPath cGp = CreateCharPath(c, ff, style, emSize, sf, useTurkishFix);
            cGp.Flatten(null, 0.20f);
            RectangleF cb = cGp.GetBounds();
            if (cb.Width <= 0 || cb.Height <= 0) continue;

            glyphChars.Add(c);
            charGps.Add(cGp);
            charBounds.Add(cb);

            if (cb.Y < textMinY) textMinY = cb.Y;
            if (cb.Y + cb.Height > textMaxY) textMaxY = cb.Y + cb.Height;
        }

        if (glyphChars.Count == 0) return mesh;

        // "Harf boyu" = basılan BÜYÜK HARF yüksekliği (ör. H, E). Fonttan bağımsızdır.
        // Kullanıcının "Kalınlık" payı her yöne eklendiği için boydan düşülür; dış ölçü tam ayarlanan değerdir.
        // (Eskiden zorunlu 0.08 mm pay vardı; küçük harflerde A/B gibi iç boşlukları kapattığı için kaldırıldı.)
        double effBoldWorld = Math.Max(0.0, boldnessWorld);
        double glyphOnlyH = Math.Max(0.5, targetHeightWorld - 2.0 * effBoldWorld);
        double scaleFactorWorld = glyphOnlyH / refGlyphH;
        double boldnessLocal = (boldnessWorld > 0) ? (boldnessWorld / scaleFactorWorld) : 0;
        double effBoldLocal = effBoldWorld / scaleFactorWorld;

        // Dikey ölçek (dünya, mm / font birimi): dış büyük harf boyu = harf boyu x dikey boy
        double requestedOuterH = targetHeightWorld * verticalStretch;
        double scaleYWorld = requestedOuterH / (refGlyphH + 2.0 * effBoldLocal);

        // Bant sınırı: yazının toplam yüksekliği (Ç, İ, Ğ gibi aksanlar + kalınlık payı + sarkma pahı) sığmalı
        bool isSingleCentered = Math.Abs(centerZLocal) < 0.5;
        double maxAllowedPhysicalH = (maxAllowedBandMm > 0.5) ? maxAllowedBandMm : (isSingleCentered ? 7.60 : 4.00);
        double chamferAngle = (overhangChamferDeg > 0.0 && overhangChamferDeg < 89.0) ? overhangChamferDeg : 0.0;
        double chamferWorld = (chamferAngle > 0.0 && embossHeight > 1e-4) ? embossHeight / Math.Tan(chamferAngle * Math.PI / 180.0) : 0.0;

        // Aksanlar (İ noktası, Ğ şapkası, Ç/Ş çengeli...) banda sığmıyorsa önce YALNIZCA aksanları basıklaştır;
        // harf gövdeleri tam boyda kalır. Yine sığmazsa aşağıdaki sınır tüm yazıyı küçültür.
        {
            float capTop = refBounds.Top, baseline = refBounds.Bottom;
            double aboveLocal = Math.Max(0.0, capTop - textMinY);
            double belowLocal = Math.Max(0.0, textMaxY - baseline);
            double k = AccentCompressionFactor(requestedOuterH, scaleYWorld * aboveLocal, scaleYWorld * belowLocal,
                                               maxAllowedPhysicalH - chamferWorld);
            if (k < 0.999)
            {
                textMinY = float.MaxValue; textMaxY = float.MinValue;
                for (int ci = 0; ci < charGps.Count; ci++)
                {
                    charGps[ci] = CompactAccents(charGps[ci], capTop, baseline, (float)k);
                    RectangleF nb = charGps[ci].GetBounds();
                    charBounds[ci] = nb;
                    if (nb.Y < textMinY) textMinY = nb.Y;
                    if (nb.Bottom > textMaxY) textMaxY = nb.Bottom;
                }
            }
        }

        double textCenterY = (textMinY + textMaxY) * 0.5;
        double textSpanH = (textMaxY > textMinY) ? (textMaxY - textMinY) : refGlyphH;
        double totalOuterH = scaleYWorld * (textSpanH + 2.0 * effBoldLocal) + chamferWorld;
        if (totalOuterH > maxAllowedPhysicalH)
        {
            double fitScaleY = (maxAllowedPhysicalH - chamferWorld) / (textSpanH + 2.0 * effBoldLocal);
            double capBefore = scaleYWorld * (refGlyphH + 2.0 * effBoldLocal);
            double capAfter = fitScaleY * (refGlyphH + 2.0 * effBoldLocal);
            if (capBefore - capAfter >= 0.02)
            LastTextFitNote = string.Format(CultureInfo.InvariantCulture,
                "UYARI: '{0}' yazısı {1:F2} mm bant sınırına sığmadığı için harf boyu {2:F2} mm yerine {3:F2} mm yapıldı (aksanlar + pah dahil toplam {4:F2} mm idi).",
                text, maxAllowedPhysicalH, capBefore, capAfter, totalOuterH);
            scaleYWorld = fitScaleY;
        }
        double scaleFactorY = scaleYWorld / zScale;

        // 1.5 Fontun orijinal doğal karakter sınırlarını ölç
        List<RectangleF> naturalBounds;
        using (Bitmap bmpDummy = new Bitmap(1, 1))
        using (Graphics gDummy = Graphics.FromImage(bmpDummy))
        using (Font fFont = new Font(ff, emSize, (FontStyle)style, GraphicsUnit.Pixel))
        {
            naturalBounds = GetNaturalCharBounds(gDummy, text, fFont, StringFormat.GenericTypographic);
        }

        List<double> charOriginsX = new List<double>();
        double extraGapLocal = (charGapWorld != 0) ? (charGapWorld / scaleFactorWorld) : 0;
        // Harfler arası asgari güvenlik boşluğu 0.25 mm (tüm fontların kendi doğal aralığını korur); negatif değer daha da yaklaştırır
        double minClearanceLocal = (0.25 + Math.Min(0.0, charGapWorld)) / scaleFactorWorld;
        double prevRightWithBoldness = double.MinValue;
        double minLeftLocal = double.MaxValue;
        double maxRightLocal = double.MinValue;

        int gIdx = 0;
        for (int i = 0; i < text.Length; i++)
        {
            if (text[i] == ' ') continue;
            if (i >= naturalBounds.Count || gIdx >= charBounds.Count) break;

            RectangleF nb = naturalBounds[i];
            RectangleF cb = charBounds[gIdx];
            double originX = nb.X + (gIdx * extraGapLocal);

            if (gIdx > 0 && prevRightWithBoldness > double.MinValue)
            {
                double reqOriginX = prevRightWithBoldness + minClearanceLocal - (cb.Left - boldnessLocal);
                if (originX < reqOriginX) originX = reqOriginX;
            }

            charOriginsX.Add(originX);
            double cLeft = originX + cb.Left - boldnessLocal;
            double cRight = originX + cb.Right + (boldnessLocal * 2.0);
            prevRightWithBoldness = originX + cb.Right + boldnessLocal;

            if (cLeft < minLeftLocal) minLeftLocal = cLeft;
            if (cRight > maxRightLocal) maxRightLocal = cRight;
            gIdx++;
        }

        if (charOriginsX.Count == 0) return mesh;

        double totalWidthLocal = maxRightLocal - minLeftLocal;
        double localTextCenterX = (minLeftLocal + maxRightLocal) * 0.5;

        double ringCenterX = 0.0;
        double ringCenterY = isCircularRing ? 0.0 : -0.2754;
        double baseRadius = isCircularRing ? circularRadiusLocal : 6.0369;

        double rCenter = isCircularRing ? (circularRadiusLocal * 1.25) : baseRadius;
        double maxSafeWidthWorld = rCenter * (maxAllowedSpanDeg * Math.PI / 180.0);

        double textTotalWidthWorld = totalWidthLocal * scaleFactorWorld;
        double fitRatio = 1.0;
        if (textTotalWidthWorld > maxSafeWidthWorld && maxSafeWidthWorld > 0)
        {
            fitRatio = maxSafeWidthWorld / textTotalWidthWorld;
            textTotalWidthWorld = maxSafeWidthWorld;
        }
        else if (autoSpread && textTotalWidthWorld < maxSafeWidthWorld && textTotalWidthWorld > 0 && charOriginsX.Count > 1 && charGapWorld >= 0.0 && charGapWorld <= 0.05)
        {
            double remainingWorld = maxSafeWidthWorld - textTotalWidthWorld;
            double extraPerGapWorld = remainingWorld / (charOriginsX.Count - 1);
            double maxAutoGapWorld = (charOriginsX.Count >= 4) ? 2.60 : 1.50;
            if (extraPerGapWorld > maxAutoGapWorld) extraPerGapWorld = maxAutoGapWorld;
            if (extraPerGapWorld > 0.05)
            {
                double extraPerGapLocal = extraPerGapWorld / scaleFactorWorld;
                for (int k = 1; k < charOriginsX.Count; k++)
                    charOriginsX[k] += k * extraPerGapLocal;
                minLeftLocal = double.MaxValue;
                maxRightLocal = double.MinValue;
                for (int k = 0; k < charOriginsX.Count; k++)
                {
                    double cLeft = charOriginsX[k] + charBounds[k].Left - boldnessLocal;
                    double cRight = charOriginsX[k] + charBounds[k].Right + (boldnessLocal * 2.0);
                    if (cLeft < minLeftLocal) minLeftLocal = cLeft;
                    if (cRight > maxRightLocal) maxRightLocal = cRight;
                }
                totalWidthLocal = maxRightLocal - minLeftLocal;
                localTextCenterX = (minLeftLocal + maxRightLocal) * 0.5;
                textTotalWidthWorld = totalWidthLocal * scaleFactorWorld;
                if (textTotalWidthWorld > maxSafeWidthWorld)
                    fitRatio = maxSafeWidthWorld / textTotalWidthWorld;
            }
        }

        double centerAngleRad = centerAngleDeg * Math.PI / 180.0;
        double baseR = baseRadius;
        double xyScale = isCircularRing ? 1.25 : 1.0;

        double effScaleXWorld = (scaleFactorWorld / xyScale) * fitRatio;
        double effScaleYWorld = scaleFactorY * zScale;
        double maxEdgeULocal = 0.20 / Math.Max(effScaleXWorld * xyScale, 1e-6);
        double maxEdgeVLocal = 2.00 / Math.Max(effScaleYWorld, 1e-6);

        for (int cIdx = 0; cIdx < glyphChars.Count; cIdx++)
        {
            GraphicsPath gp = charGps[cIdx];
            double charOriginX = charOriginsX[cIdx];

            double effBoldness = effBoldLocal;

            List<List<PointF>> allContours = BuildCleanGlyphContoursWpf(gp, effBoldness);
            if (allContours.Count == 0) continue;

            List<int> parentOuter = new List<int>();
            for (int i = 0; i < allContours.Count; i++)
            {
                int pIdx = -1;
                double areaI = Math.Abs(PolygonArea(allContours[i]));
                for (int j = 0; j < allContours.Count; j++)
                {
                    if (i == j) continue;
                    double areaJ = Math.Abs(PolygonArea(allContours[j]));
                    if (areaI >= areaJ) continue;
                    int insideCount = 0;
                    for (int k = 0; k < allContours[i].Count; k++)
                    {
                        if (PointInPolygon(allContours[i][k], allContours[j])) insideCount++;
                    }
                    if (insideCount > allContours[i].Count * 0.5)
                    {
                        if (pIdx == -1 || areaJ < Math.Abs(PolygonArea(allContours[pIdx])))
                            pIdx = j;
                    }
                }
                parentOuter.Add(pIdx);
            }

            List<int> outerIndices = new List<int>();
            Dictionary<int, List<List<PointF>>> outerHoles = new Dictionary<int, List<List<PointF>>>();
            int[] depth = new int[allContours.Count];
            for (int i = 0; i < allContours.Count; i++)
            {
                int d = 0, cur = parentOuter[i];
                while (cur != -1) { d++; cur = parentOuter[cur]; }
                depth[i] = d;
                if ((d % 2) == 0)
                {
                    outerIndices.Add(i);
                    outerHoles[i] = new List<List<PointF>>();
                }
            }
            for (int i = 0; i < allContours.Count; i++)
            {
                if ((depth[i] % 2) == 1 && parentOuter[i] != -1 && outerHoles.ContainsKey(parentOuter[i]))
                    outerHoles[parentOuter[i]].Add(allContours[i]);
            }

            foreach (int oIdx in outerIndices)
            {
                List<PointF> topOuter = new List<PointF>(allContours[oIdx]);
                List<List<PointF>> topHoles = new List<List<PointF>>();
                foreach (var h in outerHoles[oIdx])
                {
                    if (h.Count > 2) topHoles.Add(new List<PointF>(h));
                }
                if (topOuter.Count < 3) continue;

                if (PolygonArea(topOuter) < 0) topOuter.Reverse();
                foreach (var h in topHoles)
                {
                    if (PolygonArea(h) > 0) h.Reverse();
                }

                List<double> topData;
                List<int> topTri;
                TriangulateGlyphContours(topOuter, topHoles, out topData, out topTri);
                if (topTri.Count < 3) continue;

                // PER-GLYPH CURVED-U SUBDIVISION (0.20mm kavis, Z boyunca bloat yok)
                SubdivideGlyphMesh2D(topData, ref topTri, maxEdgeULocal, maxEdgeVLocal);

                // Yalnızca gerçek üçgenlerde kullanılan vertex'leri sıkıştır (0 Sahipsiz V=1 Vertex!)
                int rawPtCount = topData.Count / 2;
                int[] remap = new int[rawPtCount];
                for (int k = 0; k < rawPtCount; k++) remap[k] = -1;
                List<double> compactPts = new List<double>();
                for (int t = 0; t < topTri.Count; t++)
                {
                    int oldIdx = topTri[t];
                    if (remap[oldIdx] == -1)
                    {
                        remap[oldIdx] = compactPts.Count / 2;
                        compactPts.Add(topData[oldIdx * 2]);
                        compactPts.Add(topData[oldIdx * 2 + 1]);
                    }
                    topTri[t] = remap[oldIdx];
                }

                // Olası tek-tepe (pinch) temaslarını ayır (garantili basit manifold sınır halkaları)
                SplitNonManifoldPinchVertices2D(compactPts, topTri);

                // %100 Garantili Sınır Kenarı Çıkarma (Half-Edge: (u->v) olup (v->u) olmayanlar)
                HashSet<long> dirEdgeSet = new HashSet<long>();
                for (int t = 0; t < topTri.Count; t += 3)
                {
                    int a = topTri[t], b = topTri[t + 1], c = topTri[t + 2];
                    dirEdgeSet.Add(((long)a << 32) | (uint)b);
                    dirEdgeSet.Add(((long)b << 32) | (uint)c);
                    dirEdgeSet.Add(((long)c << 32) | (uint)a);
                }
                List<int> boundaryEdges = new List<int>();
                foreach (long ek in dirEdgeSet)
                {
                    int u = (int)(ek >> 32);
                    int v = (int)(ek & 0xFFFFFFFF);
                    long rev = ((long)v << 32) | (uint)u;
                    if (!dirEdgeSet.Contains(rev))
                    {
                        boundaryEdges.Add(u);
                        boundaryEdges.Add(v);
                    }
                }

                // Her kontur adasını izole bir SolidMesh'te kurup SignedVolume > 0 doğrula
                SolidMesh glyphSolid = new SolidMesh();
                int totalPts = compactPts.Count / 2;

                // Ön Yüz (Front: rSurf + emboss) ve Arka Kök (Back: rSurf - embed)
                // USE SURFACE: Her (theta, z) noktası için gerçek şablon yüzeyi R_actual ölçülür!
                //
                // SARKMA ÖNLEYİCİ PAH: Gövdeden dışarı taşan kısım (yüzey -> ön yüz) Z ekseninde
                // chamferShiftLocal kadar yukarı kaydırılır. Böylece harflerin alt kenarı yatay
                // bir çıkıntı (sarkma) yerine overhangChamferDeg açılı (varsayılan 45°) eğimli bir
                // yüzey olur. Ön yüz +shift/2, yüzey ve arka kök -shift/2 kaydırılır; yazının Z merkezi korunur.
                double chamferShiftLocal = 0.0;
                if (overhangChamferDeg > 0.0 && overhangChamferDeg < 89.0 && embossHeight > 1e-4)
                    chamferShiftLocal = (embossHeight / Math.Tan(overhangChamferDeg * Math.PI / 180.0)) / Math.Max(zScale, 1e-6);
                bool useChamfer = chamferShiftLocal > 1e-5;
                double zFrontShift = useChamfer ? chamferShiftLocal * 0.5 : 0.0;
                double zBackShift = useChamfer ? -chamferShiftLocal * 0.5 : 0.0;

                double[] ptTheta = new double[totalPts];
                double[] ptZ = new double[totalPts];
                for (int k = 0; k < totalPts; k++)
                {
                    double px = compactPts[k * 2];
                    double py = compactPts[k * 2 + 1];
                    double u = ((charOriginX + px) - localTextCenterX) * effScaleXWorld;
                    double v = -(py - textCenterY) * scaleFactorY;
                    ptTheta[k] = centerAngleRad + u / baseR;
                    ptZ[k] = centerZLocal + v;
                }

                for (int k = 0; k < totalPts; k++)
                {
                    double theta = ptTheta[k];
                    double z = ptZ[k] + zFrontShift;
                    double rSurf = (surfaceSampler != null)
                        ? surfaceSampler.SampleRadius(theta, z, baseRadius)
                        : baseRadius;

                    double rFront = rSurf + (embossHeight / xyScale);
                    glyphSolid.AddVertex(ringCenterX + rFront * Math.Cos(theta), ringCenterY + rFront * Math.Sin(theta), z);
                }

                int backOffsetLocal = glyphSolid.Vertices.Count;
                for (int k = 0; k < totalPts; k++)
                {
                    double theta = ptTheta[k];
                    double z = ptZ[k] + zBackShift;
                    double rSurf = (surfaceSampler != null)
                        ? surfaceSampler.SampleRadius(theta, z, baseRadius)
                        : baseRadius;

                    double rBack = rSurf - (embedDepth / xyScale);
                    glyphSolid.AddVertex(ringCenterX + rBack * Math.Cos(theta), ringCenterY + rBack * Math.Sin(theta), z);
                }

                // Pah açıkken yalnızca sınır köşeleri için gövde yüzeyinde bir ara (mid) halka kurulur.
                Dictionary<int, int> midIndex = new Dictionary<int, int>();
                if (useChamfer)
                {
                    for (int be = 0; be < boundaryEdges.Count; be++)
                    {
                        int bv = boundaryEdges[be];
                        if (midIndex.ContainsKey(bv)) continue;
                        double theta = ptTheta[bv];
                        double z = ptZ[bv] + zBackShift;
                        double rSurf = (surfaceSampler != null)
                            ? surfaceSampler.SampleRadius(theta, z, baseRadius)
                            : baseRadius;
                        midIndex[bv] = glyphSolid.Vertices.Count;
                        glyphSolid.AddVertex(ringCenterX + rSurf * Math.Cos(theta), ringCenterY + rSurf * Math.Sin(theta), z);
                    }
                }

                // Ön kapak (dışa bakan)
                for (int t = 0; t < topTri.Count; t += 3)
                    glyphSolid.AddTriangle(topTri[t], topTri[t + 2], topTri[t + 1]);

                // Arka kapak (gövde içine gömülü)
                for (int t = 0; t < topTri.Count; t += 3)
                    glyphSolid.AddTriangle(backOffsetLocal + topTri[t], backOffsetLocal + topTri[t + 1], backOffsetLocal + topTri[t + 2]);

                // Yan duvarlar (garantili su geçirmez 1-to-1 half-edge bağlantı)
                for (int be = 0; be < boundaryEdges.Count; be += 2)
                {
                    int u = boundaryEdges[be];
                    int v = boundaryEdges[be + 1];
                    int f1 = u, f2 = v;
                    int b1 = backOffsetLocal + u, b2 = backOffsetLocal + v;
                    if (useChamfer)
                    {
                        // Ön yüz -> yüzey (45° pahlı dış duvar), yüzey -> arka kök (gövde içinde radyal duvar)
                        int m1 = midIndex[u], m2 = midIndex[v];
                        glyphSolid.AddTriangle(f1, f2, m1);
                        glyphSolid.AddTriangle(f2, m2, m1);
                        glyphSolid.AddTriangle(m1, m2, b1);
                        glyphSolid.AddTriangle(m2, b2, b1);
                    }
                    else
                    {
                        glyphSolid.AddTriangle(f1, f2, b1);
                        glyphSolid.AddTriangle(f2, b2, b1);
                    }
                }

                // Hacim negatif çıkarsa normalleri dışarı çevir
                bool flipWinding = glyphSolid.ComputeSignedVolume() < 0;
                int baseV = mesh.Vertices.Count;
                foreach (var gv in glyphSolid.Vertices)
                    mesh.AddVertex(gv.x, gv.y, gv.z);
                foreach (var gt in glyphSolid.Triangles)
                {
                    if (flipWinding)
                        mesh.AddTriangle(baseV + gt.v1, baseV + gt.v3, baseV + gt.v2);
                    else
                        mesh.AddTriangle(baseV + gt.v1, baseV + gt.v2, baseV + gt.v3);
                }
            }
        }

        double finalSpanDeg = (textTotalWidthWorld / (baseR * xyScale)) * 180.0 / Math.PI;
        double mzMin = double.MaxValue, mzMax = double.MinValue;
        foreach (var v in mesh.Vertices) { if (v.z < mzMin) mzMin = v.z; if (v.z > mzMax) mzMax = v.z; }
        Console.WriteLine("Generated text '{0}': {1} verts, {2} tris (Font={3}, Gap={4:F2}mm, Boldness={5:F2}mm, Arc={6:F1} deg, SignedVol={7:F2}, Z=[{8:F3}..{9:F3}], Center={10:F3})",
            text, mesh.Vertices.Count, mesh.Triangles.Count, fontName, charGapWorld, boldnessWorld, finalSpanDeg, mesh.ComputeSignedVolume(), mzMin, mzMax, (mzMin + mzMax) * 0.5);
        return mesh;
    }

    public static void SplitAndCapRing(string modelXmlContent, out SolidMesh lowerMesh, out SolidMesh upperMesh, double splitZ = 0.0)
    {
        SolidMesh orig = ParseMeshFromModelXml(modelXmlContent);
        SplitAndCapRing(orig, out lowerMesh, out upperMesh, splitZ);
    }

    public static void SplitAndCapRing(SolidMesh orig, out SolidMesh lowerMesh, out SolidMesh upperMesh, double splitZ = 0.0)
    {
        List<Vec3> origVerts = orig.Vertices;
        List<Tri> origTris = orig.Triangles;

        lowerMesh = new SolidMesh();
        upperMesh = new SolidMesh();

        // Köşe tekilleştirme (1e-6 çözünürlük ile Exact Index haritalama)
        Dictionary<string, int> lowerVertMap = new Dictionary<string, int>();
        Dictionary<string, int> upperVertMap = new Dictionary<string, int>();

        Func<SolidMesh, Dictionary<string, int>, Vec3, int> getOrAdd = (mesh, map, v) =>
        {
            string key = string.Format(CultureInfo.InvariantCulture, "{0:F6}_{1:F6}_{2:F6}", v.x, v.y, v.z);
            int idx;
            if (map.TryGetValue(key, out idx)) return idx;
            idx = mesh.AddVertex(v.x, v.y, v.z);
            map[key] = idx;
            return idx;
        };

        // Exact edge-key tabanlı kesim önbelleği (BOS_KLIPS_9MM vs PETG tüm şablonlarda sıfır çakışma!)
        Dictionary<long, Vec3> edgeCutPt = new Dictionary<long, Vec3>();
        List<long> cutSegKeys = new List<long>(); // (edgeKeyA, edgeKeyB) çiftleri halinde
        Dictionary<long, Vec3> ptByEdgeKey = new Dictionary<long, Vec3>();

        Func<int, int, Vec3> getEdgeCut = (idx1, idx2) =>
        {
            int lo = idx1 < idx2 ? idx1 : idx2;
            int hi = idx1 < idx2 ? idx2 : idx1;
            long ek = ((long)lo << 32) | (uint)hi;
            Vec3 hit;
            if (edgeCutPt.TryGetValue(ek, out hit)) return hit;

            Vec3 p1 = origVerts[lo];
            Vec3 p2 = origVerts[hi];
            double dz = p2.z - p1.z;
            double t = Math.Abs(dz) < 1e-12 ? 0.5 : (splitZ - p1.z) / dz;
            t = Math.Max(0.0, Math.Min(1.0, t));
            hit = new Vec3(p1.x + t * (p2.x - p1.x), p1.y + t * (p2.y - p1.y), splitZ);
            edgeCutPt[ek] = hit;
            ptByEdgeKey[ek] = hit;
            return hit;
        };

        Func<int, int, long> makeEdgeKey = (idx1, idx2) =>
        {
            int lo = idx1 < idx2 ? idx1 : idx2;
            int hi = idx1 < idx2 ? idx2 : idx1;
            return ((long)lo << 32) | (uint)hi;
        };

        const double eps = 1e-7;

        foreach (var t in origTris)
        {
            int[] idxs = new int[] { t.v1, t.v2, t.v3 };
            Vec3 v1 = origVerts[t.v1], v2 = origVerts[t.v2], v3 = origVerts[t.v3];
            double z1 = v1.z - splitZ, z2 = v2.z - splitZ, z3 = v3.z - splitZ;

            bool allLower = z1 <= eps && z2 <= eps && z3 <= eps;
            bool allUpper = z1 >= -eps && z2 >= -eps && z3 >= -eps;

            if (allLower && !allUpper)
            {
                int i1 = getOrAdd(lowerMesh, lowerVertMap, v1);
                int i2 = getOrAdd(lowerMesh, lowerVertMap, v2);
                int i3 = getOrAdd(lowerMesh, lowerVertMap, v3);
                lowerMesh.AddTriangle(i1, i2, i3);
            }
            else if (allUpper && !allLower)
            {
                int i1 = getOrAdd(upperMesh, upperVertMap, v1);
                int i2 = getOrAdd(upperMesh, upperVertMap, v2);
                int i3 = getOrAdd(upperMesh, upperVertMap, v3);
                upperMesh.AddTriangle(i1, i2, i3);
            }
            else if (!(allLower && allUpper))
            {
                int[] side = new int[3];
                for (int i = 0; i < 3; i++) side[i] = (origVerts[idxs[i]].z - splitZ) > 0 ? 1 : -1;

                int solo = 0;
                if (side[0] != side[1] && side[0] != side[2]) solo = 0;
                else if (side[1] != side[0] && side[1] != side[2]) solo = 1;
                else solo = 2;

                int ia_idx = idxs[solo];
                int ib_idx = idxs[(solo + 1) % 3];
                int ic_idx = idxs[(solo + 2) % 3];

                Vec3 a = origVerts[ia_idx];
                Vec3 b = origVerts[ib_idx];
                Vec3 c = origVerts[ic_idx];

                Vec3 i_ab = getEdgeCut(ia_idx, ib_idx);
                Vec3 i_ac = getEdgeCut(ia_idx, ic_idx);
                long ek_ab = makeEdgeKey(ia_idx, ib_idx);
                long ek_ac = makeEdgeKey(ia_idx, ic_idx);

                if (side[solo] > 0)
                {
                    int ua = getOrAdd(upperMesh, upperVertMap, a);
                    int uab = getOrAdd(upperMesh, upperVertMap, i_ab);
                    int uac = getOrAdd(upperMesh, upperVertMap, i_ac);
                    upperMesh.AddTriangle(ua, uab, uac);

                    int lib = getOrAdd(lowerMesh, lowerVertMap, i_ab);
                    int lb = getOrAdd(lowerMesh, lowerVertMap, b);
                    int lc = getOrAdd(lowerMesh, lowerVertMap, c);
                    int lic = getOrAdd(lowerMesh, lowerVertMap, i_ac);
                    lowerMesh.AddTriangle(lib, lb, lc);
                    lowerMesh.AddTriangle(lib, lc, lic);

                    cutSegKeys.Add(ek_ac);
                    cutSegKeys.Add(ek_ab);
                }
                else
                {
                    int la = getOrAdd(lowerMesh, lowerVertMap, a);
                    int lab = getOrAdd(lowerMesh, lowerVertMap, i_ab);
                    int lac = getOrAdd(lowerMesh, lowerVertMap, i_ac);
                    lowerMesh.AddTriangle(la, lab, lac);

                    int uib = getOrAdd(upperMesh, upperVertMap, i_ab);
                    int ub = getOrAdd(upperMesh, upperVertMap, b);
                    int uc = getOrAdd(upperMesh, upperVertMap, c);
                    int uic = getOrAdd(upperMesh, upperVertMap, i_ac);
                    upperMesh.AddTriangle(uib, ub, uc);
                    upperMesh.AddTriangle(uib, uc, uic);

                    cutSegKeys.Add(ek_ab);
                    cutSegKeys.Add(ek_ac);
                }
            }
        }

        // Kesim segmentlerini exact edgeKey ile kapalı halkalara (loops) bağla
        Dictionary<long, long> nextEdgeKey = new Dictionary<long, long>();
        for (int s = 0; s < cutSegKeys.Count; s += 2)
        {
            long eA = cutSegKeys[s];
            long eB = cutSegKeys[s + 1];
            nextEdgeKey[eA] = eB;
        }

        HashSet<long> visitedKeys = new HashSet<long>();
        List<List<Vec3>> loops = new List<List<Vec3>>();

        foreach (long startKey in nextEdgeKey.Keys)
        {
            if (visitedKeys.Contains(startKey)) continue;
            List<Vec3> loop = new List<Vec3>();
            long curr = startKey;
            while (!visitedKeys.Contains(curr))
            {
                visitedKeys.Add(curr);
                Vec3 pt = ptByEdgeKey[curr];
                if (loop.Count == 0 || Math.Abs(pt.x - loop[loop.Count - 1].x) > 1e-7 || Math.Abs(pt.y - loop[loop.Count - 1].y) > 1e-7)
                    loop.Add(pt);
                long nxt;
                if (!nextEdgeKey.TryGetValue(curr, out nxt)) break;
                curr = nxt;
                if (curr == startKey) break;
            }
            if (loop.Count > 2)
            {
                Vec3 f = loop[0], l = loop[loop.Count - 1];
                if (Math.Abs(f.x - l.x) <= 1e-7 && Math.Abs(f.y - l.y) <= 1e-7) loop.RemoveAt(loop.Count - 1);
                if (loop.Count > 2) loops.Add(loop);
            }
        }

        Func<List<Vec3>, double> loopArea = l =>
        {
            double a = 0;
            int n = l.Count;
            for (int i = 0; i < n; i++)
            {
                int j = (i + 1) % n;
                a += l[i].x * l[j].y - l[j].x * l[i].y;
            }
            return a * 0.5;
        };

        // Gerçek Outer vs Hole Hiyerarşisi (PointInPolygon ile)
        List<List<PointF>> loops2D = new List<List<PointF>>(loops.Count);
        foreach (var l in loops)
        {
            List<PointF> p2 = new List<PointF>(l.Count);
            foreach (var v in l) p2.Add(new PointF((float)v.x, (float)v.y));
            loops2D.Add(p2);
        }

        int[] parentOuter = new int[loops.Count];
        for (int i = 0; i < loops.Count; i++) parentOuter[i] = -1;
        for (int i = 0; i < loops.Count; i++)
        {
            double ai = Math.Abs(loopArea(loops[i]));
            for (int j = 0; j < loops.Count; j++)
            {
                if (i == j) continue;
                double aj = Math.Abs(loopArea(loops[j]));
                if (ai >= aj) continue;
                if (PointInPolygon(loops2D[i][0], loops2D[j]))
                {
                    if (parentOuter[i] == -1 || aj < Math.Abs(loopArea(loops[parentOuter[i]])))
                        parentOuter[i] = j;
                }
            }
        }

        for (int i = 0; i < loops.Count; i++)
        {
            if (parentOuter[i] != -1) continue; // Delikler parent outer ile kapatılır
            List<Vec3> outer = new List<Vec3>(loops[i]);
            if (loopArea(outer) < 0) outer.Reverse();

            List<double> earcutData = new List<double>();
            List<int> holeIndices = new List<int>();
            foreach (var p in outer) { earcutData.Add(p.x); earcutData.Add(p.y); }

            for (int j = 0; j < loops.Count; j++)
            {
                if (parentOuter[j] != i) continue;
                List<Vec3> h = new List<Vec3>(loops[j]);
                if (loopArea(h) > 0) h.Reverse();
                holeIndices.Add(earcutData.Count / 2);
                foreach (var p in h) { earcutData.Add(p.x); earcutData.Add(p.y); }
            }

            List<int> tris = Earcut.Triangulate(earcutData, holeIndices, 2);
            int nPts = earcutData.Count / 2;
            int[] lowerIndices = new int[nPts];
            int[] upperIndices = new int[nPts];

            for (int p = 0; p < nPts; p++)
            {
                Vec3 pt = new Vec3(earcutData[p * 2], earcutData[p * 2 + 1], splitZ);
                lowerIndices[p] = getOrAdd(lowerMesh, lowerVertMap, pt);
                upperIndices[p] = getOrAdd(upperMesh, upperVertMap, pt);
            }

            List<int> capTris = new List<int>(tris.Count);
            bool[] usedInCap = new bool[nPts];
            for (int t = 0; t < tris.Count; t += 3)
            {
                int i1 = tris[t], i2 = tris[t + 1], i3 = tris[t + 2];
                if (i1 == i2 || i2 == i3 || i3 == i1) continue;
                double ax = earcutData[i1 * 2], ay = earcutData[i1 * 2 + 1];
                double bx = earcutData[i2 * 2], by = earcutData[i2 * 2 + 1];
                double cx = earcutData[i3 * 2], cy = earcutData[i3 * 2 + 1];
                double a2 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
                if (Math.Abs(a2) < 1e-12) continue;
                if (a2 < 0) { int tmp = i2; i2 = i3; i3 = tmp; }
                capTris.Add(i1); capTris.Add(i2); capTris.Add(i3);
                usedInCap[i1] = true; usedInCap[i2] = true; usedInCap[i3] = true;
            }

            // Earcut FilterPoints'in atladığı doğrusal (collinear) duvar orta noktalarını kapak kenarlarına geri böl (0 T-Junction!)
            List<int> skippedPts = new List<int>();
            for (int p = 0; p < nPts; p++)
            {
                if (!usedInCap[p]) skippedPts.Add(p);
            }

            if (skippedPts.Count > 0)
            {
                bool didSplit = true;
                while (skippedPts.Count > 0 && didSplit)
                {
                    didSplit = false;
                    HashSet<int> resolvedThisPass = new HashSet<int>();
                    List<int> nextCapTris = new List<int>(capTris.Count + skippedPts.Count * 6);
                    for (int t = 0; t < capTris.Count; t += 3)
                    {
                        int v0 = capTris[t], v1 = capTris[t + 1], v2 = capTris[t + 2];
                        int[] vs = new int[] { v0, v1, v2 };
                        bool triSplit = false;

                        for (int ek = 0; ek < 3 && !triSplit; ek++)
                        {
                            int ea = vs[ek];
                            int eb = vs[(ek + 1) % 3];
                            int ec = vs[(ek + 2) % 3];
                            double ax = earcutData[ea * 2], ay = earcutData[ea * 2 + 1];
                            double bx = earcutData[eb * 2], by = earcutData[eb * 2 + 1];
                            double dx = bx - ax, dy = by - ay;
                            double len2 = dx * dx + dy * dy;
                            if (len2 < 1e-12) continue;
                            double len = Math.Sqrt(len2);

                            List<KeyValuePair<double, int>> hits = null;
                            for (int sIdx = 0; sIdx < skippedPts.Count; sIdx++)
                            {
                                int mp = skippedPts[sIdx];
                                double mx = earcutData[mp * 2], my = earcutData[mp * 2 + 1];
                                double proj = ((mx - ax) * dx + (my - ay) * dy) / len2;
                                if (proj <= 1e-6 || proj >= 1.0 - 1e-6) continue;
                                double perp = Math.Abs(dx * (my - ay) - dy * (mx - ax)) / len;
                                if (perp <= 1e-4)
                                {
                                    if (hits == null) hits = new List<KeyValuePair<double, int>>();
                                    hits.Add(new KeyValuePair<double, int>(proj, mp));
                                }
                            }

                            if (hits != null && hits.Count > 0)
                            {
                                hits.Sort((h1, h2) => h1.Key.CompareTo(h2.Key));
                                int prevP = ea;
                                foreach (var hit in hits)
                                {
                                    nextCapTris.Add(prevP);
                                    nextCapTris.Add(hit.Value);
                                    nextCapTris.Add(ec);
                                    resolvedThisPass.Add(hit.Value);
                                    prevP = hit.Value;
                                }
                                nextCapTris.Add(prevP);
                                nextCapTris.Add(eb);
                                nextCapTris.Add(ec);
                                triSplit = true;
                                didSplit = true;
                            }
                        }

                        if (!triSplit)
                        {
                            nextCapTris.Add(v0);
                            nextCapTris.Add(v1);
                            nextCapTris.Add(v2);
                        }
                    }
                    if (resolvedThisPass.Count > 0)
                        skippedPts.RemoveAll(mp => resolvedThisPass.Contains(mp));
                    capTris = nextCapTris;
                }
            }

            for (int t = 0; t < capTris.Count; t += 3)
            {
                int l1 = lowerIndices[capTris[t]], l2 = lowerIndices[capTris[t + 1]], l3 = lowerIndices[capTris[t + 2]];
                if (l1 != l2 && l2 != l3 && l3 != l1)
                    lowerMesh.AddTriangle(l1, l2, l3);

                int u1 = upperIndices[capTris[t]], u2 = upperIndices[capTris[t + 1]], u3 = upperIndices[capTris[t + 2]];
                if (u1 != u2 && u2 != u3 && u3 != u1)
                    upperMesh.AddTriangle(u1, u3, u2);
            }
        }
        Console.WriteLine("Split ring: Lower={0} verts/{1} tris, Upper={2} verts/{3} tris",
            lowerMesh.Vertices.Count, lowerMesh.Triangles.Count, upperMesh.Vertices.Count, upperMesh.Triangles.Count);
    }

    // ==========================================
    // 5.5. RING CONFIGURATION & METADATA MANAGEMENT
    // ==========================================
    public class RingConfig
    {
        public GeneratorMode Mode = GeneratorMode.IsimliKlips;

        // Üst Yazı Ayarları (İsimli / Marka)
        public string TopText = "";
        public string BotText = "";
        public string FontTop = "Trebuchet MS";
        public string FontBot = "Trebuchet MS";
        public bool UseSoftG = false;

        public double TextHeightTopMm = 3.40;
        public double CharGapTopMm = 0.00;
        public double WidthScaleTop = 0.00;
        public double StretchTop = 100.0; // Dikey Boy / Esnetme Yüzdesi (%100 = 1.0)

        // Alt Yazı Ayarları
        public double TextHeightBotMm = 3.40;
        public double CharGapBotMm = 0.00;
        public double WidthScaleBot = 0.00;
        public double StretchBot = 100.0;

        // Sıralı Klips Ayarları
        public int StartNum = 1;
        public int EndNum = 10;
        public bool IncludeGender = true;
        public string SeqFont = "Trebuchet MS";
        public double SeqTextHeightMm = 3.80;
        public double SeqStretch = 100.0;
        public double SeqCharGapMm = 0.00;
        public double SeqWidthScale = 0.00;
        public double SeqLayerHeight = 0.12;

        // Geriye Uyumluluk Özellikleri
        public double TextHeightMm
        {
            get { return TextHeightTopMm; }
            set { TextHeightTopMm = value; TextHeightBotMm = value; }
        }
        public double CharGapMm
        {
            get { return CharGapTopMm; }
            set { CharGapTopMm = value; CharGapBotMm = value; }
        }
        public double WidthScale
        {
            get { return WidthScaleTop; }
            set { WidthScaleTop = value; WidthScaleBot = value; }
        }

        public double EmbossMm = 0.20;
        public double EmbedMm = 0.60;
        public double OverhangChamferDeg = 0.0;
        public double ModelHeightMm = 9.00;
        public string Material = "PLA";
        public string SpeedProfile = "fast";
        public bool NoBrim = false;
        public double LayerHeight = 0.12; // "fast" (Hızlı Baskı) veya "slow" (Yavaş Baskı)
        public string Color1Hex = "#EAB308";
        public string Color2Hex = "#DC2626";
        public string FlatBgColorHex = "#18181B";
        public string FlatTextColorHex = "#FFFFFF";
        public string DualBotColorHex = "#EAB308";
        public string DualTopColorHex = "#DC2626";
        public string DualTextColorHex = "CROSS";
        public string CreatedDate = "";

        public string ToJson()
        {
            return string.Format(CultureInfo.InvariantCulture,
                "{{\n" +
                "  \"mode\": \"{0}\",\n" +
                "  \"topText\": \"{1}\",\n" +
                "  \"botText\": \"{2}\",\n" +
                "  \"fontTop\": \"{3}\",\n" +
                "  \"fontBot\": \"{4}\",\n" +
                "  \"textHeightTopMm\": {5:F2},\n" +
                "  \"charGapTopMm\": {6:F2},\n" +
                "  \"widthScaleTop\": {7:F2},\n" +
                "  \"stretchTop\": {8:F1},\n" +
                "  \"textHeightBotMm\": {9:F2},\n" +
                "  \"charGapBotMm\": {10:F2},\n" +
                "  \"widthScaleBot\": {11:F2},\n" +
                "  \"stretchBot\": {12:F1},\n" +
                "  \"startNum\": {13},\n" +
                "  \"endNum\": {14},\n" +
                "  \"includeGender\": {15},\n" +
                "  \"seqFont\": \"{16}\",\n" +
                "  \"seqTextHeightMm\": {17:F2},\n" +
                "  \"seqStretch\": {18:F1},\n" +
                "  \"seqCharGapMm\": {19:F2},\n" +
                "  \"seqWidthScale\": {20:F2},\n" +
                "  \"embossMm\": {21:F2},\n" +
                "  \"embedMm\": {22:F2},\n" +
                "  \"material\": \"{23}\",\n" +
                "  \"color1Hex\": \"{24}\",\n" +
                "  \"color2Hex\": \"{25}\",\n" +
                "  \"speedProfile\": \"{26}\",\n" +
                "  \"useSoftG\": {27},\n" +
                "  \"seqLayerHeight\": {28:F2},\n" +
                "  \"overhangChamferDeg\": {30:F1},\n" +
                "  \"modelHeightMm\": {31:F2},\n" +
                "  \"flatBgColorHex\": \"{32}\",\n" +
                "  \"flatTextColorHex\": \"{33}\",\n" +
                "  \"dualBotColorHex\": \"{34}\",\n" +
                "  \"dualTopColorHex\": \"{35}\",\n" +
                "  \"dualTextColorHex\": \"{36}\",\n" +
                "  \"noBrim\": {37},\n" +
                "  \"createdDate\": \"{29}\"\n" +
                "}}",
                Mode.ToString(),
                EscapeJson(TopText),
                EscapeJson(BotText),
                EscapeJson(FontTop),
                EscapeJson(FontBot),
                TextHeightTopMm,
                CharGapTopMm,
                WidthScaleTop,
                StretchTop,
                TextHeightBotMm,
                CharGapBotMm,
                WidthScaleBot,
                StretchBot,
                StartNum,
                EndNum,
                IncludeGender ? "true" : "false",
                EscapeJson(SeqFont),
                SeqTextHeightMm,
                SeqStretch,
                SeqCharGapMm,
                SeqWidthScale,
                EmbossMm,
                EmbedMm,
                EscapeJson(Material),
                EscapeJson(Color1Hex),
                EscapeJson(Color2Hex),
                EscapeJson(SpeedProfile),
                UseSoftG ? "true" : "false",
                SeqLayerHeight,
                EscapeJson(CreatedDate),
                OverhangChamferDeg,
                ModelHeightMm,
                EscapeJson(FlatBgColorHex),
                EscapeJson(FlatTextColorHex),
                EscapeJson(DualBotColorHex),
                EscapeJson(DualTopColorHex),
                EscapeJson(DualTextColorHex),
                NoBrim ? "true" : "false");
        }

        public string ToReportText(string fileName)
        {
            double normH = NormalizeModelHeightMm(ModelHeightMm);
            bool isDual = normH > 5.0;
            double bandH = isDual ? normH * 0.5 : normH;
            StringBuilder sb = new StringBuilder();
            sb.AppendLine("============================================================");
            sb.AppendLine("🕊️ GÜVERCİN HALKASI ÜRETİM BİLGİLERİ VE AYAR RAPORU");
            sb.AppendLine("============================================================");
            sb.AppendLine(string.Format("Dosya Adı        : {0}", fileName));
            sb.AppendLine(string.Format("Model Tipi       : {0}", Mode == GeneratorMode.SiraliKlips ? (isDual ? "SIRALI KLİPS (Çoklu Tabla)" : "SIRALI KLİPS (Tek Tabla Düz)") : (Mode == GeneratorMode.MarkaTipi ? "MARKA TİPİ (Dairesel Halka)" : "İSİMLİ KLİPS")));
            sb.AppendLine(string.Format("Üretim Tarihi    : {0}", string.IsNullOrEmpty(CreatedDate) ? DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss") : CreatedDate));
            sb.AppendLine(string.Format("Filament Malzeme : {0}", Material));
            sb.AppendLine(string.Format("Baskı Hız Profili : {0}", SpeedProfile == "fast" ? "HIZLI BASKI (50 / 80 / 300 mm/s)" : "YAVAŞ BASKI (18 / 30 / 45 mm/s)"));
            sb.AppendLine();

            if (Mode == GeneratorMode.SiraliKlips)
            {
                sb.AppendLine("[SIRALI KLİPS BİLGİLERİ]");
                sb.AppendLine(string.Format("Numara Aralığı   : {0}..{1} ({2})", StartNum, EndNum, IncludeGender ? "+ DiŞi, ERKEK" : "Sadece Numaralar"));
                sb.AppendLine(string.Format("Yazı Tipi (Font) : {0}", SeqFont));
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Harf Boyu        : {0:F2} mm", SeqTextHeightMm));
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Dikey Boy        : %{0:0}", SeqStretch));
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Harf Boşluk (Gap): {0:F2} mm", SeqCharGapMm));
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Harf Kalınlığı   : {0:F2} mm (Boldness)", SeqWidthScale));
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Katman Yüksekliği: {0:F2} mm", SeqLayerHeight));
            }
            else
            {
                sb.AppendLine(string.Format("[{0}]", !isDual ? "TEK SATIR ORTALI YAZI" : (Mode == GeneratorMode.MarkaTipi ? "ÜST BÖLÜM (MARKA / İSİM)" : "ÜST BÖLÜM - İSİM SOYİSİM")));
                sb.AppendLine(string.Format("Yazı             : {0}", TopText));
                sb.AppendLine(string.Format("Yazı Tipi (Font) : {0}", FontTop));
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Harf Boyu        : {0:F2} mm (%{1:0} - {2:F2} mm bant içinde)", TextHeightTopMm, (TextHeightTopMm / bandH) * 100.0, bandH));
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Dikey Boy        : %{0:0} (Esnetme / Yükseklik)", StretchTop));
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Harf Boşluk (Gap): {0:F2} mm", CharGapTopMm));
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Harf Kalınlığı   : {0:F2} mm (Boldness)", WidthScaleTop));
                if (isDual)
                {
                    sb.AppendLine();
                    sb.AppendLine(string.Format("[{0}]", Mode == GeneratorMode.MarkaTipi ? "ALT BÖLÜM (SERİ NO / TELEFON)" : "ALT BÖLÜM - TELEFON NUMARASI"));
                    sb.AppendLine(string.Format("Yazı             : {0}", BotText));
                    sb.AppendLine(string.Format("Yazı Tipi (Font) : {0}", FontBot));
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Harf Boyu        : {0:F2} mm (%{1:0} - {2:F2} mm bant içinde)", TextHeightBotMm, (TextHeightBotMm / bandH) * 100.0, bandH));
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Dikey Boy        : %{0:0} (Esnetme / Yükseklik)", StretchBot));
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Harf Boşluk (Gap): {0:F2} mm", CharGapBotMm));
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Harf Kalınlığı   : {0:F2} mm (Boldness)", WidthScaleBot));
                }
            }

            sb.AppendLine();
            sb.AppendLine("[GEOMETRİ VE DİLİMLEME AYARLARI]");
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Dış Kabartma     : {0:F2} mm (Emboss)", EmbossMm));
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "İç Gömülme       : {0:F2} mm (Embed)", EmbedMm));
            sb.AppendLine(OverhangChamferDeg > 0.0
                ? string.Format(CultureInfo.InvariantCulture, "Sarkma Pahı      : {0:0} derece (harf alt kenarları eğimli)", OverhangChamferDeg)
                : "Sarkma Pahı      : 0 derece (KAPALI)");
            sb.AppendLine("Kırlangıç Kilit  : 0.20 mm (Yazı kökü gövde içinde genişler - sökülmez)");
            sb.AppendLine(string.Format("Halka Tipi       : {0}", Mode == GeneratorMode.MarkaTipi ? "Marka Tipi Dairesel Halka (310° Yay, Arkada 50° Dikiş/Seam Boşluğu)" : "Klipsli Güvercin Halkası (252° Güvenli Yay)"));
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "Toplam Halka Boyu: {0:F2} mm (Tabla teması Z = 0.00 mm)", normH));
            sb.AppendLine();
            sb.AppendLine("[BASKI RENKLERİ]");
            sb.AppendLine(string.Format("Düz Klips Zemin  : {0}", FlatBgColorHex));
            sb.AppendLine(string.Format("Düz Klips Yazı   : {0}", FlatTextColorHex));
            if (isDual)
            {
                sb.AppendLine(string.Format("Çift Alt Şerit   : {0}", DualBotColorHex));
                sb.AppendLine(string.Format("Çift Üst Şerit   : {0}", DualTopColorHex));
                if (Mode == GeneratorMode.SiraliKlips)
                    sb.AppendLine(string.Format("Çift Renk Yazı   : {0}", DualTextColorHex));
                else
                    sb.AppendLine(string.Format("Çift Yazı Düzeni : Üst yazı {0} (Alt Şerit) / Alt yazı {1} (Üst Şerit)", DualBotColorHex, DualTopColorHex));
            }
            sb.AppendLine("============================================================");
            sb.AppendLine("NOT: Bu ayarları tekrar uygulamaya yüklemek için");
            sb.AppendLine("PigeonRingGenerator'da '📂 Ayarları .3mf'den Yükle...'");
            sb.AppendLine("butonuna basıp ilgili .3mf dosyasını seçebilirsiniz.");
            sb.AppendLine("============================================================");
            return sb.ToString();
        }

        private static string EscapeJson(string s)
        {
            if (string.IsNullOrEmpty(s)) return "";
            return s.Replace("\\", "\\\\").Replace("\"", "\\\"").Replace("\r", "").Replace("\n", "\\n");
        }

        public static RingConfig FromJson(string json)
        {
            RingConfig cfg = new RingConfig();
            if (string.IsNullOrEmpty(json)) return cfg;

            string modeStr = ExtractString(json, "mode", "IsimliKlips");
            if (string.Equals(modeStr, "SiraliKlips", StringComparison.OrdinalIgnoreCase)) cfg.Mode = GeneratorMode.SiraliKlips;
            else if (string.Equals(modeStr, "MarkaTipi", StringComparison.OrdinalIgnoreCase)) cfg.Mode = GeneratorMode.MarkaTipi;
            else cfg.Mode = GeneratorMode.IsimliKlips;

            cfg.TopText = ExtractString(json, "topText", cfg.TopText);
            cfg.BotText = ExtractString(json, "botText", cfg.BotText);
            cfg.FontTop = ExtractString(json, "fontTop", cfg.FontTop);
            cfg.FontBot = ExtractString(json, "fontBot", cfg.FontBot);
            cfg.Material = ExtractString(json, "material", cfg.Material);
            cfg.Color1Hex = ExtractString(json, "color1Hex", cfg.Color1Hex);
            cfg.Color2Hex = ExtractString(json, "color2Hex", cfg.Color2Hex);
            cfg.ModelHeightMm = NormalizeModelHeightMm(ExtractDouble(json, "modelHeightMm", 9.00));
            cfg.FlatBgColorHex = ExtractString(json, "flatBgColorHex", cfg.Color1Hex);
            cfg.FlatTextColorHex = ExtractString(json, "flatTextColorHex", cfg.Color2Hex);
            cfg.DualBotColorHex = ExtractString(json, "dualBotColorHex", cfg.Color1Hex);
            cfg.DualTopColorHex = ExtractString(json, "dualTopColorHex", cfg.Color2Hex);
            cfg.DualTextColorHex = ExtractString(json, "dualTextColorHex", cfg.Mode == GeneratorMode.SiraliKlips ? "#FFFFFF" : cfg.Color2Hex);
            cfg.SpeedProfile = ExtractString(json, "speedProfile", "fast");
            cfg.NoBrim = ExtractBool(json, "noBrim", false);
            cfg.CreatedDate = ExtractString(json, "createdDate", cfg.CreatedDate);

            double legacyHeight = ExtractDouble(json, "textHeightMm", 3.40);
            double legacyGap = ExtractDouble(json, "charGapMm", 0.00);
            double legacyScale = ExtractDouble(json, "widthScale", 0.00);
            double legacyStretch = ExtractDouble(json, "stretch", 100.0);

            cfg.TextHeightTopMm = ExtractDouble(json, "textHeightTopMm", legacyHeight);
            cfg.CharGapTopMm = ExtractDouble(json, "charGapTopMm", legacyGap);
            cfg.WidthScaleTop = ExtractDouble(json, "widthScaleTop", legacyScale);
            cfg.StretchTop = ExtractDouble(json, "stretchTop", legacyStretch);

            cfg.TextHeightBotMm = ExtractDouble(json, "textHeightBotMm", legacyHeight);
            cfg.CharGapBotMm = ExtractDouble(json, "charGapBotMm", legacyGap);
            cfg.WidthScaleBot = ExtractDouble(json, "widthScaleBot", legacyScale);
            cfg.StretchBot = ExtractDouble(json, "stretchBot", legacyStretch);

            cfg.StartNum = (int)ExtractDouble(json, "startNum", 1);
            cfg.EndNum = (int)ExtractDouble(json, "endNum", 10);
            cfg.IncludeGender = ExtractBool(json, "includeGender", true);
            cfg.SeqFont = ExtractString(json, "seqFont", cfg.SeqFont);
            cfg.SeqTextHeightMm = ExtractDouble(json, "seqTextHeightMm", 3.80);
            cfg.SeqStretch = ExtractDouble(json, "seqStretch", 100.0);
            cfg.SeqCharGapMm = ExtractDouble(json, "seqCharGapMm", 0.00);
            cfg.SeqWidthScale = ExtractDouble(json, "seqWidthScale", 0.00);
            cfg.SeqLayerHeight = ExtractDouble(json, "seqLayerHeight", 0.12);

            cfg.EmbossMm = ExtractDouble(json, "embossMm", cfg.EmbossMm);
            cfg.EmbedMm = ExtractDouble(json, "embedMm", cfg.EmbedMm);
            cfg.OverhangChamferDeg = ExtractDouble(json, "overhangChamferDeg", cfg.OverhangChamferDeg);

            cfg.UseSoftG = ExtractBool(json, "useSoftG", false);

            return cfg;
        }

        private static bool ExtractBool(string json, string key, bool fallback)
        {
            var match = System.Text.RegularExpressions.Regex.Match(json, "\"" + key + "\"\\s*:\\s*(?:\"([^\"]*)\"|(true|false))", System.Text.RegularExpressions.RegexOptions.IgnoreCase);
            if (!match.Success) return fallback;
            string v = !string.IsNullOrEmpty(match.Groups[1].Value) ? match.Groups[1].Value : match.Groups[2].Value;
            if (string.Equals(v, "true", StringComparison.OrdinalIgnoreCase)) return true;
            if (string.Equals(v, "false", StringComparison.OrdinalIgnoreCase)) return false;
            return fallback;
        }

        private static string ExtractString(string json, string key, string fallback)
        {
            var match = System.Text.RegularExpressions.Regex.Match(json, "\"" + key + "\"\\s*:\\s*\"([^\"]*)\"");
            return match.Success ? match.Groups[1].Value : fallback;
        }

        private static double ExtractDouble(string json, string key, double fallback)
        {
            var match = System.Text.RegularExpressions.Regex.Match(json, "\"" + key + "\"\\s*:\\s*([0-9\\.]+)");
            if (match.Success)
            {
                double val;
                if (double.TryParse(match.Groups[1].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out val))
                    return val;
            }
            return fallback;
        }

        public static RingConfig LoadFrom3mf(string path)
        {
            if (!File.Exists(path)) return null;

            try
            {
                using (ZipArchive zip = ZipFile.OpenRead(path))
                {
                    var entry = zip.GetEntry("Metadata/pigeon_ring_config.json");
                    if (entry != null)
                    {
                        using (StreamReader sr = new StreamReader(entry.Open(), Encoding.UTF8))
                        {
                            return FromJson(sr.ReadToEnd());
                        }
                    }

                    // Eski toplu / sepet .3mf dosyaları için project_settings.config üzerinden temel ayarları kurtar
                    var projEntry = zip.GetEntry("Metadata/project_settings.config");
                    if (projEntry != null)
                    {
                        using (StreamReader sr = new StreamReader(projEntry.Open(), Encoding.UTF8))
                        {
                            string pjson = sr.ReadToEnd();
                            RingConfig fb = new RingConfig();
                            string lhStr = ExtractString(pjson, "layer_height", "0.12");
                            double lhVal;
                            if (double.TryParse(lhStr, NumberStyles.Any, CultureInfo.InvariantCulture, out lhVal) && lhVal > 0.05)
                                fb.SeqLayerHeight = lhVal;
                            string brimStr = ExtractString(pjson, "brim_type", "outer_only");
                            fb.NoBrim = string.Equals(brimStr, "no_brim", StringComparison.OrdinalIgnoreCase);
                            if (pjson.IndexOf("PETG HIZLI", StringComparison.OrdinalIgnoreCase) >= 0) fb.Material = "PETG HIZLI";
                            else if (pjson.IndexOf("PETG", StringComparison.OrdinalIgnoreCase) >= 0) fb.Material = "PETG";
                            else if (pjson.IndexOf("PLA (3 Duvar)", StringComparison.OrdinalIgnoreCase) >= 0 || pjson.IndexOf("PLA+", StringComparison.OrdinalIgnoreCase) >= 0) fb.Material = "PLA (3 Duvar)";
                            else fb.Material = "PLA";
                            return fb;
                        }
                    }

                    var modelEntry = zip.GetEntry("3D/3dmodel.model");
                    if (modelEntry != null)
                    {
                        using (StreamReader sr = new StreamReader(modelEntry.Open(), Encoding.UTF8))
                        {
                            string xml = sr.ReadToEnd();
                            var m = System.Text.RegularExpressions.Regex.Match(xml, "<metadata name=\"PigeonRingConfig\"(?: content=\"(.*?)\"|>(.*?)</metadata>)", System.Text.RegularExpressions.RegexOptions.Singleline);
                            if (m.Success)
                            {
                                string raw = !string.IsNullOrEmpty(m.Groups[1].Value) ? m.Groups[1].Value : m.Groups[2].Value;
                                string unescaped = System.Net.WebUtility.HtmlDecode(raw);
                                return FromJson(unescaped);
                            }
                        }
                    }
                }
            }
            catch { }

            string dir = Path.GetDirectoryName(path);
            string baseName = Path.GetFileNameWithoutExtension(path);
            string txtPath = Path.Combine(dir, baseName + "_bilgi.txt");
            if (!File.Exists(txtPath)) txtPath = Path.Combine(dir, baseName + ".txt");
            if (File.Exists(txtPath))
            {
                return LoadFromTextFile(txtPath);
            }

            return null;
        }

        public static RingConfig LoadFromTextFile(string path)
        {
            if (!File.Exists(path)) return null;
            try
            {
                RingConfig cfg = new RingConfig();
                string[] lines = File.ReadAllLines(path, Encoding.UTF8);
                bool inTopSection = false;
                bool inBotSection = false;
                bool inSeqSection = false;

                foreach (string line in lines)
                {
                    string trimmed = line.Trim();
                    if (trimmed.StartsWith("[ÜST BÖLÜM", StringComparison.OrdinalIgnoreCase)) { inTopSection = true; inBotSection = false; inSeqSection = false; continue; }
                    if (trimmed.StartsWith("[ALT BÖLÜM", StringComparison.OrdinalIgnoreCase)) { inTopSection = false; inBotSection = true; inSeqSection = false; continue; }
                    if (trimmed.StartsWith("[SIRALI KLİPS", StringComparison.OrdinalIgnoreCase)) { inTopSection = false; inBotSection = false; inSeqSection = true; cfg.Mode = GeneratorMode.SiraliKlips; continue; }
                    if (trimmed.StartsWith("[GEOMETRİ", StringComparison.OrdinalIgnoreCase) || trimmed.StartsWith("[BASKI", StringComparison.OrdinalIgnoreCase)) { inTopSection = false; inBotSection = false; inSeqSection = false; }

                    string[] parts = line.Split(new char[] { ':' }, 2);
                    if (parts.Length != 2) continue;
                    string k = parts[0].Trim();
                    string v = parts[1].Trim();

                    if (k.Contains("Model Tipi"))
                    {
                        if (v.Contains("SIRALI")) cfg.Mode = GeneratorMode.SiraliKlips;
                        else if (v.Contains("MARKA")) cfg.Mode = GeneratorMode.MarkaTipi;
                        else cfg.Mode = GeneratorMode.IsimliKlips;
                    }
                    else if (k.Contains("Numara Aralığı"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"(\d+)\.\.(\d+)");
                        if (m.Success)
                        {
                            int.TryParse(m.Groups[1].Value, out cfg.StartNum);
                            int.TryParse(m.Groups[2].Value, out cfg.EndNum);
                        }
                        cfg.IncludeGender = v.Contains("DiŞi");
                    }
                    else if (inSeqSection && k.Contains("Font")) cfg.SeqFont = v;
                    else if (k.Contains("Üst Bölüm (İsim)") || (inTopSection && k.Equals("Yazı", StringComparison.OrdinalIgnoreCase))) cfg.TopText = v;
                    else if (k.Contains("Üst Font") || (inTopSection && k.Contains("Font"))) cfg.FontTop = v;
                    else if (k.Contains("Alt Bölüm (Tel)") || (inBotSection && k.Equals("Yazı", StringComparison.OrdinalIgnoreCase))) cfg.BotText = v;
                    else if (k.Contains("Alt Font") || (inBotSection && k.Contains("Font"))) cfg.FontBot = v;
                    else if (k.Contains("Filament Malzeme")) cfg.Material = v;
                    else if (k.Contains("Harf Boyu"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"([0-9\.]+)");
                        if (m.Success)
                        {
                            double val;
                            if (double.TryParse(m.Groups[1].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out val))
                            {
                                if (inSeqSection) cfg.SeqTextHeightMm = val;
                                else if (inTopSection) cfg.TextHeightTopMm = val;
                                else if (inBotSection) cfg.TextHeightBotMm = val;
                                else { cfg.TextHeightTopMm = val; cfg.TextHeightBotMm = val; }
                            }
                        }
                    }
                    else if (k.Contains("Dikey Boy") || k.Contains("Esnetme"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"([0-9\.]+)");
                        if (m.Success)
                        {
                            double val;
                            if (double.TryParse(m.Groups[1].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out val))
                            {
                                if (inSeqSection) cfg.SeqStretch = val;
                                else if (inTopSection) cfg.StretchTop = val;
                                else if (inBotSection) cfg.StretchBot = val;
                                else { cfg.StretchTop = val; cfg.StretchBot = val; }
                            }
                        }
                    }
                    else if (k.Contains("Harf Boşluk"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"([0-9\.]+)");
                        if (m.Success)
                        {
                            double val;
                            if (double.TryParse(m.Groups[1].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out val))
                            {
                                if (inSeqSection) cfg.SeqCharGapMm = val;
                                else if (inTopSection) cfg.CharGapTopMm = val;
                                else if (inBotSection) cfg.CharGapBotMm = val;
                                else { cfg.CharGapTopMm = val; cfg.CharGapBotMm = val; }
                            }
                        }
                    }
                    else if (k.Contains("Harf Kalınlığı"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"([0-9\.]+)");
                        if (m.Success)
                        {
                            double val;
                            if (double.TryParse(m.Groups[1].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out val))
                            {
                                if (inSeqSection) cfg.SeqWidthScale = val;
                                else if (inTopSection) cfg.WidthScaleTop = val;
                                else if (inBotSection) cfg.WidthScaleBot = val;
                                else { cfg.WidthScaleTop = val; cfg.WidthScaleBot = val; }
                            }
                        }
                    }
                    else if (k.Contains("Dış Kabartma"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"([0-9\.]+)");
                        if (m.Success) double.TryParse(m.Groups[1].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out cfg.EmbossMm);
                    }
                    else if (k.Contains("İç Gömülme"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"([0-9\.]+)");
                        if (m.Success) double.TryParse(m.Groups[1].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out cfg.EmbedMm);
                    }
                    else if (k.Contains("Sarkma Pahı"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"([0-9\.]+)");
                        if (m.Success) double.TryParse(m.Groups[1].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out cfg.OverhangChamferDeg);
                    }
                    else if (k.Contains("Toplam Halka Boyu"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"([0-9\.]+)");
                        double val;
                        if (m.Success && double.TryParse(m.Groups[1].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out val))
                            cfg.ModelHeightMm = NormalizeModelHeightMm(val);
                    }
                    else if (k.Contains("Düz Klips Zemin"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"(#[0-9A-Fa-f]{6})");
                        if (m.Success) cfg.FlatBgColorHex = m.Groups[1].Value;
                    }
                    else if (k.Contains("Düz Klips Yazı"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"(#[0-9A-Fa-f]{6})");
                        if (m.Success) cfg.FlatTextColorHex = m.Groups[1].Value;
                    }
                    else if (k.Contains("Çift Alt Şerit"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"(#[0-9A-Fa-f]{6})");
                        if (m.Success) cfg.DualBotColorHex = m.Groups[1].Value;
                    }
                    else if (k.Contains("Çift Üst Şerit"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"(#[0-9A-Fa-f]{6})");
                        if (m.Success) cfg.DualTopColorHex = m.Groups[1].Value;
                    }
                    else if (k.Contains("Çift Renk Yazı"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"(#[0-9A-Fa-f]{6})");
                        if (m.Success) cfg.DualTextColorHex = m.Groups[1].Value;
                    }
                    else if (k.Contains("Renk 1"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"(#[0-9A-Fa-f]{6})");
                        if (m.Success) { cfg.Color1Hex = m.Groups[1].Value; cfg.FlatBgColorHex = cfg.Color1Hex; cfg.DualBotColorHex = cfg.Color1Hex; }
                    }
                    else if (k.Contains("Renk 2"))
                    {
                        var m = System.Text.RegularExpressions.Regex.Match(v, @"(#[0-9A-Fa-f]{6})");
                        if (m.Success) { cfg.Color2Hex = m.Groups[1].Value; cfg.FlatTextColorHex = cfg.Color2Hex; cfg.DualTopColorHex = cfg.Color2Hex; cfg.DualTextColorHex = cfg.Color2Hex; }
                    }
                }
                return cfg;
            }
            catch
            {
                return null;
            }
        }
    }

    public class FilamentPaletteResult
    {
        public List<string> Colors = new List<string>();
        public int FlatBgExt = 1;
        public int FlatTextExt = 1;
        public int DualBotExt = 1;
        public int DualTopExt = 1;
        public int DualTextExt = 1;
        public bool TooManyColors { get { return Colors.Count > 4; } }
    }

    public static double NormalizeModelHeightMm(double h)
    {
        double[] allowed = new double[] { 4.00, 4.50, 6.00, 8.00, 9.00 };
        double best = 9.00;
        double bestDiff = double.MaxValue;
        foreach (double a in allowed)
        {
            double d = Math.Abs(h - a);
            if (d < bestDiff) { bestDiff = d; best = a; }
        }
        return best;
    }

    public static double GetClipXyScale(double modelHeightMm)
    {
        return Math.Abs(NormalizeModelHeightMm(modelHeightMm) - 6.00) < 0.05 ? 0.85 : 1.00;
    }

    public static double ComputeSafeMaxTextMm(double bandMm)
    {
        if (bandMm >= 8.50) return 7.60;
        if (bandMm >= 7.50) return 6.70;
        if (bandMm >= 5.50) return 5.20;
        if (bandMm >= 4.25) return 4.00;
        if (bandMm >= 3.50) return 3.55;
        return Math.Round(bandMm * 0.85, 2);
    }

    public static string NormalizeHexColor(string hex, string fallback = "#FFFFFF")
    {
        string raw = string.IsNullOrEmpty(hex) ? fallback : hex.Trim();
        if (!raw.StartsWith("#")) raw = "#" + raw;
        if (raw.Length == 7) return raw.ToUpperInvariant();
        return fallback.ToUpperInvariant();
    }

    public static FilamentPaletteResult BuildFilamentPalette(bool isDualPlate,
        string flatBgHex, string flatTextHex, string dualBotHex, string dualTopHex, string dualTextHex)
    {
        FilamentPaletteResult res = new FilamentPaletteResult();
        Func<string, int> addSlot = hex =>
        {
            string norm = NormalizeHexColor(hex);
            int idx = res.Colors.IndexOf(norm);
            if (idx < 0)
            {
                res.Colors.Add(norm);
                idx = res.Colors.Count - 1;
            }
            return idx + 1;
        };

        res.FlatBgExt = addSlot(flatBgHex);
        res.FlatTextExt = addSlot(flatTextHex);
        if (isDualPlate)
        {
            res.DualBotExt = addSlot(dualBotHex);
            res.DualTopExt = addSlot(dualTopHex);
            res.DualTextExt = addSlot(dualTextHex);
        }
        else
        {
            res.DualBotExt = res.FlatBgExt;
            res.DualTopExt = res.FlatBgExt;
            res.DualTextExt = res.FlatTextExt;
        }
        return res;
    }

    public static Dictionary<string, int[]> ColorTempOverrides = new Dictionary<string, int[]>(StringComparer.OrdinalIgnoreCase);
    private static bool colorTempOverridesLoaded = false;

    public static void EnsureColorTempOverridesLoaded()
    {
        if (colorTempOverridesLoaded) return;
        colorTempOverridesLoaded = true;
        try
        {
            string p = Path.Combine(GetUserSettingsDir(), "color_temp_overrides.txt");
            if (!File.Exists(p)) return;
            foreach (string line in File.ReadAllLines(p, Encoding.UTF8))
            {
                string[] parts = line.Trim().Split('|');
                int tInit, tNorm;
                if (parts.Length >= 4 && int.TryParse(parts[2], out tInit) && int.TryParse(parts[3], out tNorm))
                {
                    string key = parts[0].Trim().ToUpperInvariant() + "|" + parts[1].Trim().ToUpperInvariant();
                    ColorTempOverrides[key] = new int[] { tInit, tNorm };
                }
            }
        }
        catch { }
    }

    public static void SaveColorTempOverrides()
    {
        try
        {
            string dir = GetUserSettingsDir();
            if (!Directory.Exists(dir)) Directory.CreateDirectory(dir);
            List<string> lines = new List<string>();
            foreach (var kv in ColorTempOverrides)
            {
                if (kv.Value != null && kv.Value.Length >= 2)
                    lines.Add(string.Format("{0}|{1}|{2}", kv.Key, kv.Value[0], kv.Value[1]));
            }
            File.WriteAllLines(Path.Combine(dir, "color_temp_overrides.txt"), lines.ToArray(), Encoding.UTF8);
        }
        catch { }
    }

    public static bool IsPlaPlusMaterial(string matType)
    {
        return string.Equals(matType, "PLA (3 Duvar)", StringComparison.OrdinalIgnoreCase) ||
               string.Equals(matType, "PLA+", StringComparison.OrdinalIgnoreCase);
    }

    public static void GetDefaultNozzleTemps(string matType, out int initTemp, out int normTemp)
    {
        bool isPlaPlus = IsPlaPlusMaterial(matType);
        bool isPla = isPlaPlus || string.Equals(matType, "PLA", StringComparison.OrdinalIgnoreCase);
        bool isPetgFast = string.Equals(matType, "PETG HIZLI", StringComparison.OrdinalIgnoreCase);
        if (isPlaPlus) { initTemp = 220; normTemp = 215; }
        else if (isPla) { initTemp = 215; normTemp = 205; }
        else if (isPetgFast) { initTemp = 240; normTemp = 240; }
        else { initTemp = 240; normTemp = 235; }
    }

    private static void ResolveSlotTempAndProfile(string matType, string output3mf, string hexColor,
        out string initTemp, out string normTemp, out string filProfileName)
    {
        EnsureColorTempOverridesLoaded();
        int defInit, defNorm;
        GetDefaultNozzleTemps(matType, out defInit, out defNorm);
        string hexNorm = string.IsNullOrEmpty(hexColor) ? "#FFFFFF" : hexColor.Trim().ToUpperInvariant();
        string key = matType.ToUpperInvariant() + "|" + hexNorm;
        int[] ov;
        if (!ColorTempOverrides.TryGetValue(key, out ov) && IsPlaPlusMaterial(matType))
            ColorTempOverrides.TryGetValue("PLA+|" + hexNorm, out ov);
        if (ov != null && ov.Length >= 2)
        {
            initTemp = ov[0].ToString(CultureInfo.InvariantCulture);
            normTemp = ov[1].ToString(CultureInfo.InvariantCulture);
            filProfileName = string.Format("Generic {0} {1} (Klips)({2})", matType, hexNorm.Replace("#", ""), Path.GetFileName(output3mf));
        }
        else
        {
            initTemp = defInit.ToString(CultureInfo.InvariantCulture);
            normTemp = defNorm.ToString(CultureInfo.InvariantCulture);
            filProfileName = string.Format("Generic {0} (Klips)({1})", matType, Path.GetFileName(output3mf));
        }
    }

    private static string EnsureProcessDiffSettings(string json)
    {
        return System.Text.RegularExpressions.Regex.Replace(
            json,
            "(\"different_settings_to_system\"\\s*:\\s*\\[\\s*\")([^\"]*)(\")",
            delegate(System.Text.RegularExpressions.Match m)
            {
                var set = new HashSet<string>(StringComparer.Ordinal);
                foreach (string part in m.Groups[2].Value.Split(new[] { ';' }, StringSplitOptions.RemoveEmptyEntries))
                    set.Add(part.Trim());
                string[] required = new[] {
                    "brim_object_gap", "brim_type", "brim_width", "bottom_shell_layers",
                    "detect_thin_wall", "enable_auto_brim", "gap_infill_speed",
                    "initial_layer_print_height", "inner_wall_speed", "internal_solid_infill_speed",
                    "layer_height", "outer_wall_speed", "prime_tower_brim_width",
                    "prime_tower_width", "prime_volume", "seam_position",
                    "small_perimeter_speed", "sparse_infill_speed", "top_shell_layers",
                    "top_shell_thickness", "top_surface_speed", "travel_speed",
                    "wall_generator", "wall_loops",
                    "wipe_tower_extra_rib_length", "wipe_tower_extra_spacing", "wipe_tower_rib_width"
                };
                foreach (string k in required) set.Add(k);
                var list = new List<string>(set);
                list.Sort(StringComparer.Ordinal);
                return m.Groups[1].Value + string.Join(";", list.ToArray()) + m.Groups[3].Value;
            },
            System.Text.RegularExpressions.RegexOptions.Singleline);
    }

    private static void ApplyProjectSlicingSettings(string tempDir, string output3mf, string matType, string speedProfile,
        double layerHeight, FilamentPaletteResult palette, Action<string> fullLog, bool noBrim = false)
    {
        bool isPlaPlus = IsPlaPlusMaterial(matType);
        bool isPla = isPlaPlus || string.Equals(matType, "PLA", StringComparison.OrdinalIgnoreCase);
        bool isPetgFast = string.Equals(matType, "PETG HIZLI", StringComparison.OrdinalIgnoreCase);
        bool effNoBrim = noBrim || !isPla;
        string slicerFilType = isPla ? "PLA" : "PETG";
        bool isFastSpeed = string.Equals(speedProfile, "fast", StringComparison.OrdinalIgnoreCase) || string.IsNullOrEmpty(speedProfile);
        int nColors = Math.Max(1, Math.Min(4, palette.Colors.Count));
        Func<string, string[]> repN = v => RepeatStr(v, nColors);

        string[] slotProfileNames = new string[nColors];
        string[] slotNormTemps = new string[nColors];
        string[] slotInitTemps = new string[nColors];
        for (int i = 0; i < nColors; i++)
        {
            string colHex = (i < palette.Colors.Count) ? palette.Colors[i] : "#FFFFFF";
            ResolveSlotTempAndProfile(matType, output3mf, colHex, out slotInitTemps[i], out slotNormTemps[i], out slotProfileNames[i]);
        }

        string filProfileName = slotProfileNames[0];
        string inheritsFil = isPla ? "Generic PLA" : "Generic PETG";

        bool effFastSpeed = isFastSpeed;
        string sOuterWallSpeed = effFastSpeed ? (isPetgFast ? "105" : "80") : "30";
        string sInnerWallSpeed = effFastSpeed ? "300" : "45";
        string sSmallPerimeterSpeed = effFastSpeed ? (isPetgFast ? "65" : "50") : "20";
        string sSparseInfillSpeed = effFastSpeed ? "270" : "50";
        string sTopSurfaceSpeed = effFastSpeed ? "200" : "30";
        string sInitialLayerSpeed = (isPla && noBrim) ? "16" : (effFastSpeed ? "50" : "18");
        string sInitialLayerInfillSpeed = (isPla && noBrim) ? "22" : (effFastSpeed ? "105" : "25");
        string sTravelSpeed = effFastSpeed ? "500" : "250";
        string sInitialLayerTravelSpeed = effFastSpeed ? "500" : "150";

        string wallLoops = "3";
        string nozzleTemp = slotNormTemps[0];
        string nozzleInitialTemp = slotInitTemps[0];
        string rangeHigh = isPla ? "230" : "265";
        string rangeLow = isPla ? "190" : "220";
        string bedTemp = isPla ? ((isFastSpeed && !noBrim) ? "65" : (noBrim ? "65" : "60")) : "75";
        string bedInitialTemp = isPla ? "65" : "80";
        string retLength = "1.0";
        string retSpeed = "45";
        string deretSpeed = "40";
        string wipeDist = "3";
        string fanMin = isPlaPlus ? "50" : (isPla ? "100" : (isPetgFast ? "15" : "10"));
        string fanMax = isPlaPlus ? "65" : (isPla ? "100" : (isPetgFast ? "35" : "30"));
        string flowRatio = "0.93";
        string maxVolSpeed = isPla ? "16" : (isPetgFast ? "15" : "12");

        double effLayerH = (layerHeight > 0.05) ? layerHeight : (isPetgFast ? 0.16 : 0.12);
        string layerHeightStr = effLayerH.ToString("F2", CultureInfo.InvariantCulture);
        string procInherits = "fdm_process_U1_" + layerHeightStr;
        string settingIdStr = (Math.Abs(effLayerH - 0.16) < 0.01) ? "GP107" : ((Math.Abs(effLayerH - 0.20) < 0.01) ? "GP004" : "GP004");
        string btmShell = (effLayerH >= 0.15) ? "4" : "5";
        string topShell = (Math.Abs(effLayerH - 0.16) < 0.01) ? "6" : "5";
        string topThick = (effLayerH >= 0.15) ? "1.0" : "0.6";
        string procName = isFastSpeed
            ? string.Format("{0}mm Standard @Snapmaker U1 (0.4 nozzle)", layerHeightStr)
            : string.Format("{0}mm Color Mixing @Snapmaker U1 (0.4 nozzle)", layerHeightStr);

        if (fullLog != null)
            fullLog(string.Format("[5/5] Dilimleme parametreleri ({0}) ve {1} renkli {2} profili uygulanıyor...",
                isFastSpeed ? "HIZLI BASKI" : "YAVAŞ BASKI", nColors, matType));

        // 1. Metadata/process_settings_1.config (YALNIZCA resmi process parametreleri; makine/filament anahtarları yasaktır)
        string procPath = Path.Combine(tempDir, "Metadata", "process_settings_1.config");
        if (File.Exists(procPath))
        {
            string json = File.ReadAllText(procPath, Encoding.UTF8);
            json = SetJsonVal(json, "name", procName);
            json = SetJsonVal(json, "print_settings_id", procName);
            json = SetJsonArray(json, "compatible_printers", "Snapmaker U1 (0.4 nozzle)");
            json = SetJsonVal(json, "from", "project");
            json = SetJsonVal(json, "inherits", procInherits);
            json = SetJsonVal(json, "layer_height", layerHeightStr);
            json = SetJsonVal(json, "initial_layer_print_height", "0.20");
            json = SetJsonVal(json, "bottom_shell_layers", btmShell);
            json = SetJsonVal(json, "top_shell_layers", topShell);
            json = SetJsonVal(json, "top_shell_thickness", topThick);
            json = SetJsonVal(json, "support_top_z_distance", layerHeightStr);
            json = SetJsonVal(json, "support_bottom_z_distance", layerHeightStr);
            json = SetJsonVal(json, "wall_generator", "classic");
            json = SetJsonVal(json, "detect_thin_wall", "0");
            json = SetJsonVal(json, "enable_arc_fitting", "0");
            json = SetJsonVal(json, "line_width", "0.42");
            json = SetJsonVal(json, "outer_wall_line_width", "0.42");
            json = SetJsonVal(json, "inner_wall_line_width", "0.45");
            json = SetJsonVal(json, "initial_layer_line_width", "0.50");
            json = SetJsonVal(json, "wall_loops", wallLoops);
            json = SetJsonVal(json, "sparse_infill_density", "100%");
            json = SetJsonVal(json, "sparse_infill_pattern", "rectilinear");
            json = SetJsonVal(json, "outer_wall_speed", sOuterWallSpeed);
            json = SetJsonVal(json, "inner_wall_speed", sInnerWallSpeed);
            json = SetJsonVal(json, "small_perimeter_speed", sSmallPerimeterSpeed);
            json = SetJsonVal(json, "sparse_infill_speed", sSparseInfillSpeed);
            json = SetJsonVal(json, "top_surface_speed", sTopSurfaceSpeed);
            json = SetJsonVal(json, "initial_layer_speed", sInitialLayerSpeed);
            json = SetJsonVal(json, "initial_layer_infill_speed", sInitialLayerInfillSpeed);
            json = SetJsonVal(json, "travel_speed", sTravelSpeed);
            json = SetJsonVal(json, "initial_layer_travel_speed", sInitialLayerTravelSpeed);
            json = SetJsonVal(json, "reduce_infill_retraction", "0");
            json = SetJsonVal(json, "seam_position", "back");
            json = SetJsonVal(json, "wipe_on_loops", "1");
            json = SetJsonVal(json, "role_based_wipe_speed", "1");
            json = SetJsonVal(json, "brim_type", effNoBrim ? "no_brim" : "outer_only");
            json = SetJsonVal(json, "brim_width", effNoBrim ? "0" : "2");
            json = SetJsonVal(json, "brim_object_gap", "0.14");
            json = SetJsonVal(json, "enable_auto_brim", "0");
            json = SetJsonVal(json, "elefant_foot_compensation", "0");
            if (isPla && effNoBrim) json = SetJsonVal(json, "auxiliary_fan", "0");
            json = EnsureProcessDiffSettings(json);
            json = ApplyU1PrimeTowerProcessSettings(json, true, isPla);
            json = SetJsonVal(json, "reduce_crossing_wall", "1");
            json = SetJsonVal(json, "max_travel_detour_distance", "30");
            File.WriteAllText(procPath, json, Encoding.UTF8);
        }

        // 2. Metadata/project_settings.config
        string projPath = Path.Combine(tempDir, "Metadata", "project_settings.config");
        if (File.Exists(projPath))
        {
            string json = File.ReadAllText(projPath, Encoding.UTF8);
            json = SetJsonVal(json, "print_settings_id", procName);
            json = SetJsonVal(json, "name", procName);
            json = SetJsonVal(json, "setting_id", settingIdStr);
            json = SetJsonVal(json, "inherits", procInherits);
            json = SetJsonVal(json, "layer_height", layerHeightStr);
            json = SetJsonVal(json, "initial_layer_print_height", "0.20");
            json = SetJsonVal(json, "bottom_shell_layers", btmShell);
            json = SetJsonVal(json, "top_shell_layers", topShell);
            json = SetJsonVal(json, "top_shell_thickness", topThick);
            json = SetJsonVal(json, "support_top_z_distance", layerHeightStr);
            json = SetJsonVal(json, "support_bottom_z_distance", layerHeightStr);
            json = SetJsonVal(json, "wall_generator", "classic");
            json = SetJsonVal(json, "detect_thin_wall", "0");
            json = SetJsonVal(json, "enable_arc_fitting", "0");
            json = SetJsonVal(json, "line_width", "0.42");
            json = SetJsonVal(json, "outer_wall_line_width", "0.42");
            json = SetJsonVal(json, "inner_wall_line_width", "0.45");
            json = SetJsonVal(json, "initial_layer_line_width", "0.50");
            json = SetJsonVal(json, "wall_loops", wallLoops);
            json = SetJsonVal(json, "sparse_infill_density", "100%");
            json = SetJsonVal(json, "sparse_infill_pattern", "rectilinear");
            json = SetJsonVal(json, "outer_wall_speed", sOuterWallSpeed);
            json = SetJsonVal(json, "inner_wall_speed", sInnerWallSpeed);
            json = SetJsonVal(json, "small_perimeter_speed", sSmallPerimeterSpeed);
            json = SetJsonVal(json, "sparse_infill_speed", sSparseInfillSpeed);
            json = SetJsonVal(json, "top_surface_speed", sTopSurfaceSpeed);
            json = SetJsonVal(json, "initial_layer_speed", sInitialLayerSpeed);
            json = SetJsonVal(json, "initial_layer_infill_speed", sInitialLayerInfillSpeed);
            json = SetJsonVal(json, "travel_speed", sTravelSpeed);
            json = SetJsonVal(json, "initial_layer_travel_speed", sInitialLayerTravelSpeed);
            json = SetJsonVal(json, "reduce_infill_retraction", "0");
            json = SetJsonVal(json, "seam_position", "back");
            json = SetJsonVal(json, "wipe_on_loops", "1");
            json = SetJsonVal(json, "role_based_wipe_speed", "1");
            json = SetJsonVal(json, "brim_type", effNoBrim ? "no_brim" : "outer_only");
            json = SetJsonVal(json, "brim_width", effNoBrim ? "0" : "2");
            json = SetJsonVal(json, "brim_object_gap", "0.14");
            json = SetJsonVal(json, "enable_auto_brim", "0");
            json = SetJsonVal(json, "elefant_foot_compensation", "0");
            if (isPla && effNoBrim) json = SetJsonVal(json, "auxiliary_fan", "0");
            json = EnsureProcessDiffSettings(json);

            json = ApplyU1PrimeTowerProcessSettings(json, false, isPla);
            json = ApplyU1PrimeTowerMachineSettings(json);
            json = ApplyU1PrimeTowerFilamentSettings(json, nColors, isPla);
            json = SetJsonArray(json, "wipe_tower_x", repN("25"));
            json = SetJsonArray(json, "wipe_tower_y", repN("195"));
            json = SetJsonVal(json, "reduce_crossing_wall", "1");
            json = SetJsonVal(json, "max_travel_detour_distance", "30");

            json = SetJsonArray(json, "filament_colour", palette.Colors.ToArray());
            json = SetJsonArray(json, "filament_type", repN(slicerFilType));
            json = SetJsonArray(json, "filament_settings_id", slotProfileNames);
            json = SetJsonArray(json, "nozzle_temperature", slotNormTemps);
            json = SetJsonArray(json, "nozzle_temperature_initial_layer", slotInitTemps);
            json = SetJsonArray(json, "nozzle_temperature_range_high", repN(rangeHigh));
            json = SetJsonArray(json, "nozzle_temperature_range_low", repN(rangeLow));
            json = SetJsonArray(json, "hot_plate_temp", repN(bedTemp));
            json = SetJsonArray(json, "hot_plate_temp_initial_layer", repN(bedInitialTemp));
            json = SetJsonArray(json, "textured_plate_temp", repN(bedTemp));
            json = SetJsonArray(json, "textured_plate_temp_initial_layer", repN(bedInitialTemp));
            json = SetJsonArray(json, "filament_max_volumetric_speed", repN(maxVolSpeed));
            json = SetJsonArray(json, "fan_min_speed", repN(fanMin));
            json = SetJsonArray(json, "fan_max_speed", repN(fanMax));
            json = SetJsonArray(json, "filament_flow_ratio", repN(flowRatio));
            json = SetJsonArray(json, "filament_retraction_length", repN(retLength));
            json = SetJsonArray(json, "filament_retraction_speed", repN(retSpeed));
            json = SetJsonArray(json, "filament_deretraction_speed", repN(deretSpeed));
            json = SetJsonArray(json, "filament_retract_when_changing_layer", repN("1"));
            json = SetJsonArray(json, "filament_wipe", repN("1"));
            json = SetJsonArray(json, "filament_wipe_distance", repN(wipeDist));
            json = SetJsonArray(json, "retraction_length", repN(retLength));
            json = SetJsonArray(json, "retraction_speed", repN(retSpeed));
            json = SetJsonArray(json, "deretraction_speed", repN(deretSpeed));
            json = SetJsonArray(json, "retract_before_wipe", repN("70%"));
            json = SetJsonArray(json, "wipe", repN("1"));
            json = SetJsonArray(json, "wipe_distance", repN(wipeDist));
            json = SetJsonArray(json, "z_hop", repN("0"));

            string[] fmat = new string[nColors * nColors];
            for (int r = 0; r < nColors; r++)
                for (int c = 0; c < nColors; c++)
                    fmat[r * nColors + c] = (r == c) ? "0" : "240";
            json = SetJsonArray(json, "flush_volumes_matrix", fmat);
            json = SetJsonArray(json, "flush_volumes_vector", repN("240"));
            json = SetJsonArray(json, "wiping_volumes_extruders", repN("240"));
            json = SetJsonVal(json, "flush_multiplier", "1");
            File.WriteAllText(projPath, json, Encoding.UTF8);
        }

        // 3. Metadata/filament_settings_1..N.config
        string fil1Path = Path.Combine(tempDir, "Metadata", "filament_settings_1.config");
        if (File.Exists(fil1Path))
        {
            string fjsonBase = File.ReadAllText(fil1Path, Encoding.UTF8);
            fjsonBase = SetJsonVal(fjsonBase, "from", "project");
            fjsonBase = SetJsonVal(fjsonBase, "inherits", inheritsFil);
            fjsonBase = SetJsonArray(fjsonBase, "filament_type", slicerFilType);
            fjsonBase = SetJsonArray(fjsonBase, "filament_vendor", "Generic");
            fjsonBase = SetJsonArray(fjsonBase, "nozzle_temperature_range_high", rangeHigh);
            fjsonBase = SetJsonArray(fjsonBase, "nozzle_temperature_range_low", rangeLow);
            fjsonBase = SetJsonArray(fjsonBase, "hot_plate_temp", bedTemp);
            fjsonBase = SetJsonArray(fjsonBase, "hot_plate_temp_initial_layer", bedInitialTemp);
            fjsonBase = SetJsonArray(fjsonBase, "textured_plate_temp", bedTemp);
            fjsonBase = SetJsonArray(fjsonBase, "textured_plate_temp_initial_layer", bedInitialTemp);
            fjsonBase = SetJsonArray(fjsonBase, "filament_max_volumetric_speed", maxVolSpeed);
            fjsonBase = SetJsonArray(fjsonBase, "fan_min_speed", fanMin);
            fjsonBase = SetJsonArray(fjsonBase, "fan_max_speed", fanMax);
            fjsonBase = SetJsonArray(fjsonBase, "filament_flow_ratio", flowRatio);
            fjsonBase = SetJsonArray(fjsonBase, "filament_retraction_length", retLength);
            fjsonBase = SetJsonArray(fjsonBase, "filament_retraction_speed", retSpeed);
            fjsonBase = SetJsonArray(fjsonBase, "filament_deretraction_speed", deretSpeed);
            fjsonBase = SetJsonArray(fjsonBase, "filament_retract_when_changing_layer", "1");
            fjsonBase = SetJsonArray(fjsonBase, "filament_wipe", "1");
            fjsonBase = SetJsonArray(fjsonBase, "filament_wipe_distance", wipeDist);
            fjsonBase = SetJsonArray(fjsonBase, "filament_retract_before_wipe", "70%");
            fjsonBase = SetJsonArray(fjsonBase, "filament_z_hop", "0");
            fjsonBase = ApplyU1PrimeTowerFilamentSettings(fjsonBase, 1, isPla);
            for (int fi = 1; fi <= nColors; fi++)
            {
                string fjson = SetJsonArray(fjsonBase, "filament_settings_id", slotProfileNames[fi - 1]);
                fjson = SetJsonVal(fjson, "name", slotProfileNames[fi - 1]);
                fjson = SetJsonArray(fjson, "nozzle_temperature", slotNormTemps[fi - 1]);
                fjson = SetJsonArray(fjson, "nozzle_temperature_initial_layer", slotInitTemps[fi - 1]);
                File.WriteAllText(Path.Combine(tempDir, "Metadata", string.Format("filament_settings_{0}.config", fi)), fjson, Encoding.UTF8);
            }
        }
        for (int fi = nColors + 1; fi <= 16; fi++)
        {
            string extraFil = Path.Combine(tempDir, "Metadata", string.Format("filament_settings_{0}.config", fi));
            if (File.Exists(extraFil)) File.Delete(extraFil);
        }

        // 4. Metadata/machine_settings_1.config
        string machPath = Path.Combine(tempDir, "Metadata", "machine_settings_1.config");
        if (File.Exists(machPath))
        {
            string json = File.ReadAllText(machPath, Encoding.UTF8);
            json = SetJsonVal(json, "name", "Snapmaker U1 (0.4 nozzle)");
            json = SetJsonVal(json, "printer_model", "Snapmaker U1");
            json = SetJsonVal(json, "printer_settings_id", "Snapmaker U1 (0.4 nozzle)");
            json = SetJsonVal(json, "from", "project");
            json = SetJsonVal(json, "default_print_profile", procName);
            json = SetJsonArray(json, "compatible_printers", "Snapmaker U1 (0.4 nozzle)");
            json = SetJsonArray(json, "default_filament_profile", slotProfileNames);
            json = SetJsonArray(json, "retraction_length", retLength, retLength, retLength, retLength);
            json = SetJsonArray(json, "retraction_speed", retSpeed, retSpeed, retSpeed, retSpeed);
            json = SetJsonArray(json, "deretraction_speed", deretSpeed, deretSpeed, deretSpeed, deretSpeed);
            json = SetJsonArray(json, "retract_before_wipe", "70%", "70%", "70%", "70%");
            json = SetJsonArray(json, "wipe", "1", "1", "1", "1");
            json = SetJsonArray(json, "wipe_distance", wipeDist, wipeDist, wipeDist, wipeDist);
            json = SetJsonArray(json, "z_hop", "0", "0", "0", "0");
            json = SetJsonArray(json, "retract_when_changing_layer", "1", "1", "1", "1");
            json = ApplyU1PrimeTowerMachineSettings(json);
            File.WriteAllText(machPath, json, Encoding.UTF8);
        }
    }

    // ==========================================
    // 5.6. SEQUENTIAL MULTI-PLATE EXECUTION (SIRALI KLİPS)
    // ==========================================
    public static List<string> BuildLabels(int startNum, int endNum, bool includeGender)
    {
        List<string> list = new List<string>();
        int pad = endNum >= 100 ? 3 : 2;
        string fmt = "D" + pad;
        for (int i = startNum; i <= endNum; i++)
        {
            list.Add(i.ToString(fmt));
        }
        if (includeGender)
        {
            list.Add("DİŞİ");
            list.Add("ERKEK");
        }
        return list;
    }

    public static List<string> BuildCustomLabels(string raw)
    {
        var list = new List<string>();
        if (string.IsNullOrWhiteSpace(raw)) return list;
        string[] parts = raw.Split(new[] { ',', ';', '\r', '\n', '\t', ' ' }, StringSplitOptions.RemoveEmptyEntries);
        foreach (string p in parts)
        {
            string t = p.Trim();
            if (t.Length > 0) list.Add(t);
        }
        return list;
    }

    public static bool ExecuteSequentialGeneration(string backup3mf, string output3mf, 
                                                   int startNum, int endNum, bool includeGender,
                                                   double textHeightWorld, double embossMm, double embedMm,
                                                   string fontName, double charGapMm, double widthScale,
                                                   Action<string> log, string material = "PLA",
                                                   string color1Hex = "#FFFF00", string color2Hex = "#FF0000",
                                                   string color3Hex = "#FFFFFF",
                                                   double stretchY = 100.0,
                                                   string speedProfile = "fast",
                                                   double layerHeight = 0.12,
                                                   bool autoSpread = false,
                                                   List<string> customLabels = null,
                                                   double modelHeightMm = 9.00,
                                                   string flatBgColorHex = null,
                                                   string flatTextColorHex = null,
                                                   string dualTextColorHex = null,
                                                   bool noBrim = false)
    {
        output3mf = output3mf.Trim('"', '\'').TrimEnd('\\', '/');
        string logPath = Path.Combine(GetAppDataDir(), "generator.log");
        Action<string> fullLog = s =>
        {
            try { File.AppendAllText(logPath, s + "\r\n", Encoding.UTF8); } catch { }
            if (log != null) log(s);
            try { Console.WriteLine(s); } catch { }
        };

        try
        {
            if (string.IsNullOrEmpty(fontName)) fontName = "Trebuchet MS";
            modelHeightMm = NormalizeModelHeightMm(modelHeightMm);
            bool isDualPlate = modelHeightMm > 5.0;
            double maxBandTextMm = ComputeSafeMaxTextMm(modelHeightMm);
            if (textHeightWorld > modelHeightMm) textHeightWorld = modelHeightMm;

            string flatBg = NormalizeHexColor(string.IsNullOrEmpty(flatBgColorHex) ? color1Hex : flatBgColorHex);
            string flatText = NormalizeHexColor(string.IsNullOrEmpty(flatTextColorHex) ? color3Hex : flatTextColorHex);
            string dualBot = NormalizeHexColor(color1Hex);
            string dualTop = NormalizeHexColor(color2Hex);
            string dualText = NormalizeHexColor(string.IsNullOrEmpty(dualTextColorHex) ? color3Hex : dualTextColorHex);

            FilamentPaletteResult palette = BuildFilamentPalette(isDualPlate, flatBg, flatText, dualBot, dualTop, dualText);
            if (palette.TooManyColors)
            {
                fullLog(string.Format("HATA: Snapmaker U1 en fazla 4 renk destekler! Şu anda {0} farklı renk seçili ({1}). Lütfen renk sayısını 4 veya altına düşürün.",
                    palette.Colors.Count, string.Join(", ", palette.Colors.ToArray())));
                return false;
            }

            bool isPlaPlus = IsPlaPlusMaterial(material);
            bool isPla = isPlaPlus || string.Equals(material, "PLA", StringComparison.OrdinalIgnoreCase);
            bool isPetgFast = string.Equals(material, "PETG HIZLI", StringComparison.OrdinalIgnoreCase);
            string matType = isPlaPlus ? "PLA (3 Duvar)" : (isPla ? "PLA" : (isPetgFast ? "PETG HIZLI" : "PETG"));
            bool isFastSpeed = string.Equals(speedProfile, "fast", StringComparison.OrdinalIgnoreCase) || string.IsNullOrEmpty(speedProfile);

            bool isCustom = (customLabels != null && customLabels.Count > 0);
            List<string> labels = isCustom ? new List<string>(customLabels) : BuildLabels(startNum, endNum, includeGender);
            int count = labels.Count;

            fullLog("=== GÜVERCİN SIRALI KLİPS ÜRETİCİ BAŞLATILDI ===");
            fullLog(string.Format("Tarih/Saat: {0}", DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss")));
            fullLog(string.Format("Seçilen Malzeme (Filament): {0} | Model Yüksekliği: {1:F2} mm", matType, modelHeightMm));
            fullLog(isCustom
                ? string.Format("Tekil Numaralar: {0} (Toplam: {1} Adet)", string.Join(", ", labels), count)
                : string.Format("Numara Aralığı: {0}..{1} {2} (Toplam: {3} Adet)",
                    startNum, endNum, includeGender ? "(+ DiŞi, ERKEK)" : "", count));
            fullLog(string.Format("Toplam Benzersiz Renk ({0}/4): {1}", palette.Colors.Count, string.Join(", ", palette.Colors.ToArray())));
            fullLog(isDualPlate ? ("Hedef: 2 Ayrı Tabla (" + count + "şer Sıralı Klips)") : ("Hedef: Tek Tabla (Düz Renk, " + count + " Sıralı Klips)"));
            fullLog(string.Format("Tabla 1: Düz Renk ({0} [E{1}] Gövde, {2} [E{3}] Yazı)", flatBg, palette.FlatBgExt, flatText, palette.FlatTextExt));
            if (isDualPlate)
                fullLog(string.Format("Tabla 2: Çift Şerit ({0} [E{1}] Alt / {2} [E{3}] Üst Gövde, {4} [E{5}] Yazı)",
                    dualBot, palette.DualBotExt, dualTop, palette.DualTopExt, dualText, palette.DualTextExt));
            fullLog(string.Format("Yazı: Font={0} | Boyut={1:F2} mm (Dikey: %{2:0}) | Gap={3:F2} mm | Kalınlık={4:F2} mm", fontName, textHeightWorld, stretchY, charGapMm, widthScale));
            fullLog(string.Format("Kabartma (Emboss): {0:F2} mm | İç Gömülme (Embed): {1:F2} mm", embossMm, embedMm));

            if (!File.Exists(backup3mf))
            {
                fullLog("HATA: Şablon dosyası bulunamadı: " + backup3mf);
                return false;
            }

            // 1. Orijinal halka modelini oku
            fullLog("[1/5] Şablon dosyasından halka geometrisi okunuyor...");
            string ringXml = "";
            using (ZipArchive zip = ZipFile.OpenRead(backup3mf))
            {
                foreach (var e in zip.Entries)
                {
                    if (e.FullName.EndsWith(".model", StringComparison.OrdinalIgnoreCase) && !e.FullName.Contains("3dmodel.model"))
                    {
                        using (StreamReader sr = new StreamReader(e.Open(), Encoding.UTF8))
                        {
                            ringXml = sr.ReadToEnd();
                        }
                        break;
                    }
                }
                if (string.IsNullOrEmpty(ringXml))
                {
                    var mEntry = zip.GetEntry("3D/3dmodel.model");
                    if (mEntry != null)
                    {
                        using (StreamReader sr = new StreamReader(mEntry.Open(), Encoding.UTF8))
                        {
                            ringXml = sr.ReadToEnd();
                        }
                    }
                }
            }
            if (string.IsNullOrEmpty(ringXml))
            {
                fullLog("HATA: Şablon zip içinde halka model XML verisi bulunamadı.");
                return false;
            }

            // 2. Ham tek parça gövdeyi oku, dinamik Z ölçeğini hesapla ve Use-Surface örnekleyici kur
            SolidMesh wholeRing = ParseMeshFromModelXml(ringXml);
            {
                int movedLock = RelaxClipLockGeometry(wholeRing, 1.0);
                if (movedLock > 0)
                    fullLog(string.Format("  -> Kilit geçme toleransı rahatlatıldı ({0} köşe, ~0.40 mm boşluk).", movedLock));
            }
            List<string> twoColorPaint = null;
            SolidMesh twoColorRing = null;
            if (isDualPlate && palette.DualTopExt != palette.DualBotExt)
            {
                twoColorRing = BuildTwoColorBody(wholeRing, out twoColorPaint, PaintCodeForExtruder(palette.DualTopExt));
                fullLog(string.Format("Çift renk gövde: alt yarı E{0}, üst yarı E{1} (sınır tam orta yükseklikte, {2} -> {3} üçgen, gövde tek parça).",
                    palette.DualBotExt, palette.DualTopExt, wholeRing.Triangles.Count, twoColorRing.Triangles.Count));
            }
            int plate2RingId = (twoColorRing != null) ? 2 : 1;
            double origMinZ = double.MaxValue, origMaxZ = double.MinValue;
            foreach (var v in wholeRing.Vertices) { if (v.z < origMinZ) origMinZ = v.z; if (v.z > origMaxZ) origMaxZ = v.z; }
            double origH = (origMaxZ > origMinZ) ? (origMaxZ - origMinZ) : 7.168;
            double splitZ = (origMinZ + origMaxZ) * 0.5;
            double dynZScale = modelHeightMm / origH;
            double compTz = -0.616014361;
            double seqPosZ = -(origMinZ + compTz) * dynZScale;

            RingSurfaceSampler surfaceSampler = new RingSurfaceSampler(wholeRing, 0.0, -0.2754);

            fullLog(string.Format(CultureInfo.InvariantCulture, "[2/5] Tek parça {0:F2} mm gövde korunuyor (bölme yok)...", modelHeightMm));
            fullLog(string.Format("  -> Tek Parça Gövde: {0} köşe, {1} üçgen | Z=[{2:F3}, {3:F3}] (dynZScale={4:F6})", wholeRing.Vertices.Count, wholeRing.Triangles.Count, origMinZ, origMaxZ, dynZScale));

            // 3. Sıralı yazı mesh'lerini üret (Use-Surface + Per-Glyph, 237.5° simetrik merkez / 275.0° kilit korumalı yay)
            fullLog(string.Format("[3/5] {0} adet sıralı Use-Surface silindirik yazı üretiliyor (Yükseklik={1:F2}mm)...", count, textHeightWorld));
            List<SolidMesh> textMeshes = new List<SolidMesh>();
            for (int i = 0; i < labels.Count; i++)
            {
                string lbl = labels[i];
                LastTextFitNote = null;
                SolidMesh tm = GenerateDistributedCylindricalText(lbl, fontName, textHeightWorld, splitZ, 237.5, embedMm, embossMm, dynZScale, charGapMm, 0, widthScale, 275.0, stretchY / 100.0, false, 0.0, 0.0, true, surfaceSampler, -1.0, autoSpread, maxBandTextMm);
                if (LastTextFitNote != null) fullLog(LastTextFitNote);
                textMeshes.Add(tm);
                fullLog(string.Format("  -> [{0}/{1}] Yazı '{2}': {3} köşe, {4} üçgen", i + 1, count, lbl, tm.Vertices.Count, tm.Triangles.Count));
            }

            // 4. Geçici çalışma dizini oluştur
            fullLog("[4/5] Multi-plate 3MF proje yapısı inşa ediliyor...");
            string tempDir = Path.Combine(Path.GetTempPath(), "pigeon_seq_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(tempDir);

            // Şablon dosyaları çıkar
            using (ZipArchive zip = ZipFile.OpenRead(backup3mf))
            {
                foreach (var e in zip.Entries)
                {
                    if (string.IsNullOrEmpty(e.Name) || e.FullName.EndsWith("/") || e.FullName.EndsWith(@"\"))
                        continue;
                    if (e.FullName.StartsWith("3D/Objects/", StringComparison.OrdinalIgnoreCase) ||
                        e.FullName.StartsWith("3D/_rels/", StringComparison.OrdinalIgnoreCase))
                        continue;

                    string destPath = Path.Combine(tempDir, e.FullName.Replace('/', Path.DirectorySeparatorChar));
                    Directory.CreateDirectory(Path.GetDirectoryName(destPath));
                    e.ExtractToFile(destPath, true);
                }
            }

            // Izgara hesabı: her tabla için dinamik kolon ve satır
            int cols = (int)Math.Ceiling(Math.Sqrt(count * 1.3));
            if (cols < 4) cols = 4;
            int rows = (int)Math.Ceiling((double)count / cols);

            double stepX = 20.0;
            double stepY = 20.0;

            double startX1 = 130.0 - (cols - 1) * stepX * 0.5;
            double startY1 = 130.0 - (rows - 1) * stepY * 0.5;

            double startX2 = 480.0 - (cols - 1) * stepX * 0.5;
            double startY2 = 130.0 - (rows - 1) * stepY * 0.5;

            // 5. 3D/3dmodel.model dosyasını oluştur
            string model3DPath = Path.Combine(tempDir, "3D", "3dmodel.model");
            using (StreamWriter sw = new StreamWriter(model3DPath, false, Encoding.UTF8))
            {
                sw.WriteLine("<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
                sw.WriteLine("<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">");
                sw.WriteLine(" <metadata name=\"Application\">Snapmaker_Orca-1.10.1</metadata>");
                sw.WriteLine(" <metadata name=\"Snapmaker_Orca:3mfVersion\">1</metadata>");
                sw.WriteLine(" <resources>");

                // Object 1: ring_whole (Tabla 1, düz renk gövde, boyasız)
                // Object 2: ring_cift_renk (Tabla 2, alt/üst şerit boyalı tek parça gövde - sadece çift renk tablada)
                WriteRingObject(sw, 1, wholeRing, null);
                if (twoColorRing != null)
                    WriteRingObject(sw, 2, twoColorRing, twoColorPaint);

                // Objects 4..(4 + count - 1): text meshes
                for (int i = 0; i < count; i++)
                {
                    int objId = 4 + i;
                    sw.WriteLine(string.Format("  <object id=\"{0}\" type=\"model\">", objId));
                    sw.WriteLine("   <mesh>");
                    sw.WriteLine("    <vertices>");
                    foreach (var v in textMeshes[i].Vertices)
                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "     <vertex x=\"{0:F6}\" y=\"{1:F6}\" z=\"{2:F6}\"/>", v.x, v.y, v.z));
                    sw.WriteLine("    </vertices>");
                    sw.WriteLine("    <triangles>");
                    foreach (var t in textMeshes[i].Triangles)
                        sw.WriteLine(string.Format("     <triangle v1=\"{0}\" v2=\"{1}\" v3=\"{2}\"/>", t.v1, t.v2, t.v3));
                    sw.WriteLine("    </triangles>");
                    sw.WriteLine("   </mesh>");
                    sw.WriteLine("  </object>");
                }

                // Assembly Objects:
                // Plate 1: 4+count .. 4+2*count-1
                // Plate 2: 4+2*count .. 4+3*count-1 (yalnızca isDualPlate iken)
                int nextObjId = 4 + count;
                for (int i = 0; i < count; i++)
                {
                    int textObjId = 4 + i;
                    sw.WriteLine(string.Format("  <object id=\"{0}\" type=\"model\">", nextObjId++));
                    sw.WriteLine("   <components>");
                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "    <component objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 -0.23797 -0.07058 {0:F6}\"/>", compTz));
                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "    <component objectid=\"{0}\" transform=\"1 0 0 0 1 0 0 0 1 -0.23797 -0.07058 {1:F6}\"/>", textObjId, compTz));
                    sw.WriteLine("   </components>");
                    sw.WriteLine("  </object>");
                }

                if (isDualPlate)
                {
                    for (int i = 0; i < count; i++)
                    {
                        int textObjId = 4 + i;
                        sw.WriteLine(string.Format("  <object id=\"{0}\" type=\"model\">", nextObjId++));
                        sw.WriteLine("   <components>");
                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "    <component objectid=\"{0}\" transform=\"1 0 0 0 1 0 0 0 1 -0.23797 -0.07058 {1:F6}\"/>", plate2RingId, compTz));
                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "    <component objectid=\"{0}\" transform=\"1 0 0 0 1 0 0 0 1 -0.23797 -0.07058 {1:F6}\"/>", textObjId, compTz));
                        sw.WriteLine("   </components>");
                        sw.WriteLine("  </object>");
                    }
                }

                sw.WriteLine(" </resources>");
                sw.WriteLine(" <build>");

                // Plate 1 build items
                double seqXyScale = GetClipXyScale(modelHeightMm);
                for (int i = 0; i < count; i++)
                {
                    int assId = 4 + count + i;
                    int row = i / cols;
                    int col = i % cols;
                    double posX = startX1 + col * stepX;
                    double posY = startY1 + row * stepY;

                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "  <item objectid=\"{0}\" transform=\"{1:F7} {2:F7} 0 {3:F7} {1:F7} 0 0 0 {4:F6} {5:F6} {6:F6} {7:F6}\" printable=\"1\"/>",
                        assId, 0.8209808 * seqXyScale, 0.5709558 * seqXyScale, -0.5709558 * seqXyScale, dynZScale, posX, posY, seqPosZ));
                }

                // Plate 2 build items
                if (isDualPlate)
                {
                    for (int i = 0; i < count; i++)
                    {
                        int assId = 4 + 2 * count + i;
                        int row = i / cols;
                        int col = i % cols;
                        double posX = startX2 + col * stepX;
                        double posY = startY2 + row * stepY;

                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture,
                            "  <item objectid=\"{0}\" transform=\"{1:F7} {2:F7} 0 {3:F7} {1:F7} 0 0 0 {4:F6} {5:F6} {6:F6} {7:F6}\" printable=\"1\"/>",
                            assId, 0.8209808 * seqXyScale, 0.5709558 * seqXyScale, -0.5709558 * seqXyScale, dynZScale, posX, posY, seqPosZ));
                    }
                }

                sw.WriteLine(" </build>");
                sw.WriteLine("</model>");
            }

            // 6. Metadata/model_settings.config oluştur
            StringBuilder fmapSb = new StringBuilder();
            for (int fi = 1; fi <= palette.Colors.Count; fi++) { if (fi > 1) fmapSb.Append(" "); fmapSb.Append(fi); }
            string fmapStr = fmapSb.ToString();

            string modelSettingsPath = Path.Combine(tempDir, "Metadata", "model_settings.config");
            using (StreamWriter sw = new StreamWriter(modelSettingsPath, false, Encoding.UTF8))
            {
                sw.WriteLine("<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
                sw.WriteLine("<config>");

                // Plate 1 Assemblies
                for (int i = 0; i < count; i++)
                {
                    int assId = 4 + count + i;
                    int textObjId = 4 + i;
                    string name = "Klips_" + MakeSafeFileName(labels[i]) + "_Duz";

                    sw.WriteLine(string.Format("  <object id=\"{0}\">", assId));
                    sw.WriteLine(string.Format("    <metadata key=\"name\" value=\"{0}\"/>", name));
                    sw.WriteLine("    <part id=\"1\" subtype=\"normal_part\">");
                    sw.WriteLine("      <metadata key=\"name\" value=\"ring_whole\"/>");
                    sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", palette.FlatBgExt));
                    sw.WriteLine("    </part>");
                    sw.WriteLine(string.Format("    <part id=\"{0}\" subtype=\"normal_part\">", textObjId));
                    sw.WriteLine(string.Format("      <metadata key=\"name\" value=\"text_{0}\"/>", MakeSafeFileName(labels[i])));
                    sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", palette.FlatTextExt));
                    sw.WriteLine("    </part>");
                    sw.WriteLine("  </object>");
                }

                // Plate 2 Assemblies
                if (isDualPlate)
                {
                    for (int i = 0; i < count; i++)
                    {
                        int assId = 4 + 2 * count + i;
                        int textObjId = 4 + i;
                        string name = "Klips_" + MakeSafeFileName(labels[i]) + "_CiftRenk";

                        sw.WriteLine(string.Format("  <object id=\"{0}\">", assId));
                        sw.WriteLine(string.Format("    <metadata key=\"name\" value=\"{0}\"/>", name));
                        sw.WriteLine(string.Format("    <part id=\"{0}\" subtype=\"normal_part\">", plate2RingId));
                        sw.WriteLine(string.Format("      <metadata key=\"name\" value=\"{0}\"/>", twoColorPaint != null ? "ring_cift_renk" : "ring_whole"));
                        sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", palette.DualBotExt));
                        sw.WriteLine("    </part>");
                        sw.WriteLine(string.Format("    <part id=\"{0}\" subtype=\"normal_part\">", textObjId));
                        sw.WriteLine(string.Format("      <metadata key=\"name\" value=\"text_{0}\"/>", MakeSafeFileName(labels[i])));
                        sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", palette.DualTextExt));
                        sw.WriteLine("    </part>");
                        sw.WriteLine("  </object>");
                    }
                }

                sw.WriteLine("  <plate>");
                sw.WriteLine("    <metadata key=\"plater_id\" value=\"1\"/>");
                sw.WriteLine("    <metadata key=\"plater_name\" value=\"1-Duz Renk\"/>");
                sw.WriteLine("    <metadata key=\"locked\" value=\"false\"/>");
                sw.WriteLine(string.Format("    <metadata key=\"filament_maps\" value=\"{0}\"/>", fmapStr));
                sw.WriteLine("    <metadata key=\"thumbnail_file\" value=\"Metadata/plate_1.png\"/>");
                sw.WriteLine("    <metadata key=\"top_file\" value=\"Metadata/top_1.png\"/>");
                sw.WriteLine("    <metadata key=\"pick_file\" value=\"Metadata/pick_1.png\"/>");
                for (int i = 0; i < count; i++)
                {
                    int assId = 4 + count + i;
                    sw.WriteLine("    <model_instance>");
                    sw.WriteLine(string.Format("      <metadata key=\"object_id\" value=\"{0}\"/>", assId));
                    sw.WriteLine("      <metadata key=\"instance_id\" value=\"0\"/>");
                    sw.WriteLine(string.Format("      <metadata key=\"identify_id\" value=\"{0}\"/>", 100 + assId));
                    sw.WriteLine("    </model_instance>");
                }
                sw.WriteLine("  </plate>");

                if (isDualPlate)
                {
                    sw.WriteLine("  <plate>");
                    sw.WriteLine("    <metadata key=\"plater_id\" value=\"2\"/>");
                    sw.WriteLine("    <metadata key=\"plater_name\" value=\"2-Cift Renk\"/>");
                    sw.WriteLine("    <metadata key=\"locked\" value=\"false\"/>");
                    sw.WriteLine(string.Format("    <metadata key=\"filament_maps\" value=\"{0}\"/>", fmapStr));
                    sw.WriteLine("    <metadata key=\"thumbnail_file\" value=\"Metadata/plate_1.png\"/>");
                    sw.WriteLine("    <metadata key=\"top_file\" value=\"Metadata/top_1.png\"/>");
                    sw.WriteLine("    <metadata key=\"pick_file\" value=\"Metadata/pick_1.png\"/>");
                    for (int i = 0; i < count; i++)
                    {
                        int assId = 4 + 2 * count + i;
                        sw.WriteLine("    <model_instance>");
                        sw.WriteLine(string.Format("      <metadata key=\"object_id\" value=\"{0}\"/>", assId));
                        sw.WriteLine("      <metadata key=\"instance_id\" value=\"0\"/>");
                        sw.WriteLine(string.Format("      <metadata key=\"identify_id\" value=\"{0}\"/>", 100 + assId));
                        sw.WriteLine("    </model_instance>");
                    }
                    sw.WriteLine("  </plate>");
                }

                sw.WriteLine("  <assemble>");
                for (int i = 0; i < count; i++)
                {
                    int assId = 4 + count + i;
                    int row = i / cols;
                    int col = i % cols;
                    double posX = startX1 + col * stepX;
                    double posY = startY1 + row * stepY;
                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "   <assemble_item object_id=\"{0}\" instance_id=\"0\" transform=\"0.8209808 0.5709558 0 -0.5709558 0.8209808 0 0 0 {1:F6} {2:F6} {3:F6} {4:F6}\" offset=\"0 0 0.6118\" />",
                        assId, dynZScale, posX, posY, seqPosZ));
                }

                if (isDualPlate)
                {
                    for (int i = 0; i < count; i++)
                    {
                        int assId = 4 + 2 * count + i;
                        int row = i / cols;
                        int col = i % cols;
                        double posX = startX2 + col * stepX;
                        double posY = startY2 + row * stepY;
                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture,
                            "   <assemble_item object_id=\"{0}\" instance_id=\"0\" transform=\"0.8209808 0.5709558 0 -0.5709558 0.8209808 0 0 0 {1:F6} {2:F6} {3:F6} {4:F6}\" offset=\"0 0 0.6118\" />",
                            assId, dynZScale, posX, posY, seqPosZ));
                    }
                }
                sw.WriteLine("  </assemble>");
                sw.WriteLine("</config>");
            }

            // 7. Slicer ve Filament Ayarları
            ApplyProjectSlicingSettings(tempDir, output3mf, matType, speedProfile, layerHeight, palette, fullLog, noBrim);

            // JSON Metadata kaydet
            RingConfig seqCfg = new RingConfig();
            seqCfg.Mode = GeneratorMode.SiraliKlips;
            seqCfg.StartNum = startNum;
            seqCfg.EndNum = endNum;
            seqCfg.IncludeGender = includeGender;
            seqCfg.SeqFont = fontName;
            seqCfg.SeqTextHeightMm = textHeightWorld;
            seqCfg.SeqStretch = stretchY;
            seqCfg.SeqCharGapMm = charGapMm;
            seqCfg.SeqWidthScale = widthScale;
            seqCfg.SeqLayerHeight = layerHeight;
            seqCfg.EmbossMm = embossMm;
            seqCfg.EmbedMm = embedMm;
            seqCfg.OverhangChamferDeg = DefaultOverhangChamferDeg;
            seqCfg.ModelHeightMm = modelHeightMm;
            seqCfg.Material = material;
            seqCfg.SpeedProfile = isFastSpeed ? "fast" : "slow";
            seqCfg.Color1Hex = dualBot;
            seqCfg.Color2Hex = dualTop;
            seqCfg.FlatBgColorHex = flatBg;
            seqCfg.FlatTextColorHex = flatText;
            seqCfg.DualBotColorHex = dualBot;
            seqCfg.DualTopColorHex = dualTop;
            seqCfg.DualTextColorHex = dualText;
            seqCfg.CreatedDate = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss");

            string configJsonPath = Path.Combine(tempDir, "Metadata", "pigeon_ring_config.json");
            File.WriteAllText(configJsonPath, seqCfg.ToJson(), Encoding.UTF8);

            // Ensure _rels/.rels
            string rootRelsPath = Path.Combine(tempDir, "_rels", ".rels");
            Directory.CreateDirectory(Path.GetDirectoryName(rootRelsPath));
            using (StreamWriter sw = new StreamWriter(rootRelsPath, false, Encoding.UTF8))
            {
                sw.WriteLine("<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
                sw.WriteLine("<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">");
                sw.WriteLine(" <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel-1\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>");
                sw.WriteLine("</Relationships>");
            }

            // Özel font göm
            try
            {
                string metaFontsDir = Path.Combine(tempDir, "Metadata", "Fonts");
                string fontFile = FontManager.GetFontFilePath(fontName);
                if (!string.IsNullOrEmpty(fontFile) && File.Exists(fontFile))
                {
                    Directory.CreateDirectory(metaFontsDir);
                    string dest = Path.Combine(metaFontsDir, Path.GetFileName(fontFile));
                    File.Copy(fontFile, dest, true);
                    fullLog(string.Format("  -> Özel font 3MF içine gömüldü: {0}", Path.GetFileName(fontFile)));
                }
            }
            catch { }

            // ZIP paketi oluştur
            CleanResidualMetadata(tempDir);

            if (File.Exists(output3mf)) File.Delete(output3mf);
            CreateZipArchive(tempDir, output3mf);

            // Bilgi raporu kaydet
            try
            {
                string infoPath = Path.Combine(Path.GetDirectoryName(output3mf), Path.GetFileNameWithoutExtension(output3mf) + "_bilgi.txt");
                File.WriteAllText(infoPath, seqCfg.ToReportText(Path.GetFileName(output3mf)), Encoding.UTF8);
                fullLog(string.Format("Ayar ve Bilgi Raporu Kaydedildi: {0}", Path.GetFileName(infoPath)));
            }
            catch (Exception exInfo)
            {
                fullLog("Bilgi raporu kaydedilemedi: " + exInfo.Message);
            }

            try { Directory.Delete(tempDir, true); } catch { }

            fullLog(string.Format("BAŞARILI: '{0}' multi-plate sıralı projesi kusursuz oluşturuldu!\n", output3mf));
            return true;
        }
        catch (Exception ex)
        {
            fullLog(string.Format("KRİTİK HATA: {0}\n{1}", ex.Message, ex.StackTrace));
            return false;
        }
    }

    // ==========================================
    // 6. CORE 3MF GENERATION ENGINE (İSİMLİ KLİPS & MARKA TİPİ)
    // ==========================================
    public static bool ExecuteGeneration(string topText, string botText, string backup3mf, string output3mf, 
                                         double embossMm, double embedMm, 
                                         string fontTop, string fontBot, 
                                         double textHeightTopMm, double textHeightBotMm, 
                                         double charGapTopMm, double charGapBotMm, 
                                         double widthScaleTop, double widthScaleBot,
                                         Action<string> log, string material = "PLA",
                                         string color1Hex = "#FFFF00", string color2Hex = "#FF0000",
                                         double stretchTop = 100.0, double stretchBot = 100.0,
                                         bool isMarkaTipi = false,
                                         string speedProfile = "fast",
                                         bool useTurkishFix = true,
                                         bool autoSpread = false,
                                         bool autoSpreadBot = false,
                                         double modelHeightMm = 9.00,
                                         string flatBgColorHex = null,
                                         string flatTextColorHex = null,
                                         string dualTextColorHex = null,
                                         bool noBrim = false,
                                         double layerHeight = -1.0)
    {
        string logPath = Path.Combine(GetAppDataDir(), "generator.log");
        Action<string> fullLog = s =>
        {
            try { File.AppendAllText(logPath, s + "\r\n", Encoding.UTF8); } catch { }
            if (log != null) log(s);
            try { Console.WriteLine(s); } catch { }
        };

        try
        {
            if (string.IsNullOrEmpty(fontTop)) fontTop = "Trebuchet MS";
            if (string.IsNullOrEmpty(fontBot)) fontBot = fontTop;

            modelHeightMm = NormalizeModelHeightMm(modelHeightMm);
            bool isDualPlate = modelHeightMm > 5.0;
            double bandMm = isDualPlate ? modelHeightMm * 0.5 : modelHeightMm;
            double maxBandTextMm = ComputeSafeMaxTextMm(bandMm);

            string flatBg = NormalizeHexColor(string.IsNullOrEmpty(flatBgColorHex) ? color1Hex : flatBgColorHex);
            string flatText = NormalizeHexColor(string.IsNullOrEmpty(flatTextColorHex) ? color2Hex : flatTextColorHex);
            string dualBot = NormalizeHexColor(color1Hex);
            string dualTop = NormalizeHexColor(color2Hex);
            bool hasExplicitDualText = !string.IsNullOrEmpty(dualTextColorHex) && !string.Equals(dualTextColorHex, "CROSS", StringComparison.OrdinalIgnoreCase);
            string dualText = hasExplicitDualText ? NormalizeHexColor(dualTextColorHex) : dualBot;

            FilamentPaletteResult palette = BuildFilamentPalette(isDualPlate, flatBg, flatText, dualBot, dualTop, dualText);
            if (palette.TooManyColors)
            {
                fullLog(string.Format("HATA: Snapmaker U1 en fazla 4 renk destekler! Şu anda {0} farklı renk seçili ({1}). Lütfen renk sayısını 4 veya altına düşürün.",
                    palette.Colors.Count, string.Join(", ", palette.Colors.ToArray())));
                return false;
            }

            bool isPlaPlus = IsPlaPlusMaterial(material);
            bool isPla = isPlaPlus || string.Equals(material, "PLA", StringComparison.OrdinalIgnoreCase);
            bool isPetgFast = string.Equals(material, "PETG HIZLI", StringComparison.OrdinalIgnoreCase);
            string matType = isPlaPlus ? "PLA (3 Duvar)" : (isPla ? "PLA" : (isPetgFast ? "PETG HIZLI" : "PETG"));
            bool isFastSpeed = string.Equals(speedProfile, "fast", StringComparison.OrdinalIgnoreCase) || string.IsNullOrEmpty(speedProfile);

            topText = ConvertSpecialTurkishUpperLetters(topText, useTurkishFix);
            botText = ConvertSpecialTurkishUpperLetters(botText, useTurkishFix);
            string dOnly = "";
            foreach (char c in botText) if (char.IsDigit(c)) dOnly += c;
            if (dOnly.Length == 10 || dOnly.Length == 11 || (dOnly.Length >= 12 && dOnly.StartsWith("90")) || dOnly.Length == 15)
            {
                botText = FormatPhoneNumber(dOnly);
            }

            fullLog(string.Format("=== {0} {1} 3MF Üretici Başlatıldı ===", isMarkaTipi ? "MARKA TİPİ (Dairesel Halka)" : "GÜVERCİN İSİMLİ KLİPS", isDualPlate ? "Çift Tablalı" : "Tek Tablalı"));
            fullLog(string.Format("Tarih/Saat: {0}", DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss")));
            fullLog(string.Format("Seçilen Malzeme (Filament): {0} | Model Yüksekliği: {1:F2} mm", matType, modelHeightMm));
            fullLog(string.Format("Toplam Benzersiz Renk ({0}/4): {1}", palette.Colors.Count, string.Join(", ", palette.Colors.ToArray())));
            fullLog(string.Format("Tabla 1 (Düz): Zemin={0} [E{1}] | Yazı={2} [E{3}]", flatBg, palette.FlatBgExt, flatText, palette.FlatTextExt));
            if (isDualPlate)
                fullLog(string.Format("Tabla 2 (Çift Şerit): Alt Şerit/Üst Yazı={0} [E{1}] | Üst Şerit/Alt Yazı={2} [E{3}]",
                    dualBot, palette.DualBotExt, dualTop, palette.DualTopExt));
            fullLog(string.Format("Baskı Hız Profili: {0} ({1})", isFastSpeed ? "HIZLI BASKI" : "YAVAŞ BASKI", isFastSpeed ? "Standart Hızlar: 50 / 80 / 300 mm/s" : "Güvenli İlk Katman: 18 / 30 / 45 mm/s"));
            fullLog(string.Format(isDualPlate ? "Üst Yazı: '{0}' (Font: {1}, Boy: {2:F2}mm, Dikey: %{3:0}, Gap: {4:F2}mm, Boldness: {5:F2}mm)" : "Ortalı Tek Yazı: '{0}' (Font: {1}, Boy: {2:F2}mm, Dikey: %{3:0}, Gap: {4:F2}mm, Boldness: {5:F2}mm)", topText, fontTop, textHeightTopMm, stretchTop, charGapTopMm, widthScaleTop));
            if (isDualPlate)
                fullLog(string.Format("Alt Yazı: '{0}' (Font: {1}, Boy: {2:F2}mm, Dikey: %{3:0}, Gap: {4:F2}mm, Boldness: {5:F2}mm)", botText, fontBot, textHeightBotMm, stretchBot, charGapBotMm, widthScaleBot));
            fullLog(string.Format("Geometri: Emboss={0:F2}mm, Embed={1:F2}mm, Toplam Yükseklik={2:F2}mm (Z=0.00mm Tabla)", embossMm, embedMm, modelHeightMm));
            fullLog(DefaultOverhangChamferDeg > 0.0
                ? string.Format(CultureInfo.InvariantCulture, "Sarkma Önleyici Pah: {0:0}° (harf alt kenarları eğimli, desteksiz basılır)", DefaultOverhangChamferDeg)
                : "Sarkma Önleyici Pah: KAPALI (radyal yan duvarlar)");

            if (!File.Exists(backup3mf))
            {
                fullLog(string.Format("HATA: Şablon dosya bulunamadı: {0}", backup3mf));
                return false;
            }

            RingConfig currentConfig = new RingConfig();
            currentConfig.Mode = isMarkaTipi ? GeneratorMode.MarkaTipi : GeneratorMode.IsimliKlips;
            currentConfig.TopText = topText;
            currentConfig.BotText = botText;
            currentConfig.FontTop = fontTop;
            currentConfig.FontBot = fontBot;
            currentConfig.TextHeightTopMm = textHeightTopMm;
            currentConfig.CharGapTopMm = charGapTopMm;
            currentConfig.WidthScaleTop = widthScaleTop;
            currentConfig.StretchTop = stretchTop;
            currentConfig.TextHeightBotMm = textHeightBotMm;
            currentConfig.CharGapBotMm = charGapBotMm;
            currentConfig.WidthScaleBot = widthScaleBot;
            currentConfig.StretchBot = stretchBot;
            currentConfig.EmbossMm = embossMm;
            currentConfig.EmbedMm = embedMm;
            currentConfig.OverhangChamferDeg = DefaultOverhangChamferDeg;
            currentConfig.ModelHeightMm = modelHeightMm;
            currentConfig.Material = matType;
            currentConfig.SpeedProfile = isFastSpeed ? "fast" : "slow";
            currentConfig.NoBrim = noBrim;
            currentConfig.SeqLayerHeight = (layerHeight > 0.05) ? layerHeight : (isPetgFast ? 0.16 : 0.12);
            currentConfig.Color1Hex = dualBot;
            currentConfig.Color2Hex = dualTop;
            currentConfig.FlatBgColorHex = flatBg;
            currentConfig.FlatTextColorHex = flatText;
            currentConfig.DualBotColorHex = dualBot;
            currentConfig.DualTopColorHex = dualTop;
            currentConfig.DualTextColorHex = dualText;
            currentConfig.CreatedDate = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss");

            // Extract template ring XML
            fullLog("[1/5] Şablon dosyasından halka geometrisi okunuyor...");
            string ringXml = "";
            using (ZipArchive zip = ZipFile.OpenRead(backup3mf))
            {
                foreach (var e in zip.Entries)
                {
                    if (e.FullName.EndsWith(".model", StringComparison.OrdinalIgnoreCase) && !e.FullName.Contains("3dmodel.model"))
                    {
                        using (StreamReader sr = new StreamReader(e.Open(), Encoding.UTF8))
                        {
                            ringXml = sr.ReadToEnd();
                        }
                        break;
                    }
                }
                if (string.IsNullOrEmpty(ringXml))
                {
                    var mEntry = zip.GetEntry("3D/3dmodel.model");
                    if (mEntry != null)
                    {
                        using (StreamReader sr = new StreamReader(mEntry.Open(), Encoding.UTF8))
                        {
                            ringXml = sr.ReadToEnd();
                        }
                    }
                }
            }

            if (string.IsNullOrEmpty(ringXml))
            {
                fullLog("HATA: Şablon zip içinde halka model XML verisi bulunamadı.");
                return false;
            }

            // Ham tek parça gövdeyi oku, dinamik Z ölçeğini hesapla ve Use-Surface örnekleyici kur
            SolidMesh wholeRing = ParseMeshFromModelXml(ringXml);
            if (!isMarkaTipi)
            {
                int movedLock = RelaxClipLockGeometry(wholeRing, 1.0);
                if (movedLock > 0)
                    fullLog(string.Format("  -> Kilit geçme toleransı rahatlatıldı ({0} köşe, ~0.40 mm boşluk).", movedLock));
            }
            List<string> twoColorPaint = null;
            SolidMesh twoColorRing = null;
            if (isDualPlate && palette.DualTopExt != palette.DualBotExt)
            {
                twoColorRing = BuildTwoColorBody(wholeRing, out twoColorPaint, PaintCodeForExtruder(palette.DualTopExt));
                fullLog(string.Format("Çift renk gövde: alt yarı E{0}, üst yarı E{1} (sınır tam orta yükseklikte, {2} -> {3} üçgen, gövde tek parça).",
                    palette.DualBotExt, palette.DualTopExt, wholeRing.Triangles.Count, twoColorRing.Triangles.Count));
            }
            int plate2RingId = (twoColorRing != null) ? 2 : 1;
            double origMinZ = double.MaxValue, origMaxZ = double.MinValue;
            foreach (var v in wholeRing.Vertices) { if (v.z < origMinZ) origMinZ = v.z; if (v.z > origMaxZ) origMaxZ = v.z; }
            double origH = (origMaxZ > origMinZ) ? (origMaxZ - origMinZ) : (isMarkaTipi ? 8.000 : 7.168);
            double splitZ = (origMinZ + origMaxZ) * 0.5;
            double dynZScale = modelHeightMm / origH;
            double zHalfLocal = origH * 0.5;
            double centerZTopLocal = isDualPlate ? (splitZ + zHalfLocal * 0.5) : splitZ;
            double centerZBotLocal = splitZ - zHalfLocal * 0.5;
            double compTz = isMarkaTipi ? 0.0 : -0.616014361;
            double isimPosZ = -(origMinZ + compTz) * dynZScale;

            RingSurfaceSampler surfaceSampler = new RingSurfaceSampler(wholeRing, 0.0, isMarkaTipi ? 0.0 : -0.2754);

            fullLog(string.Format(CultureInfo.InvariantCulture, "[2/5] Tek parça {0:F2} mm gövde korunuyor (bölme yok)...", modelHeightMm));
            fullLog(string.Format("  -> Tek Parça Gövde: {0} köşe, {1} üçgen | Z=[{2:F3}, {3:F3}] (dynZScale={4:F6})", wholeRing.Vertices.Count, wholeRing.Triangles.Count, origMinZ, origMaxZ, dynZScale));

            // Generate cylindrical text meshes (Use-Surface + <= 0.15mm Per-Glyph)
            fullLog("[3/5] Use-Surface silindirik kabartma yazı geometrisi üretiliyor...");
            SolidMesh textTop, textBot = null;

            if (isMarkaTipi)
            {
                const double maxSpanMarka = 310.0;
                const double centerAngleMarka = 234.082;
                LastTextFitNote = null;
                textTop = GenerateDistributedCylindricalText(topText, fontTop, textHeightTopMm, centerZTopLocal, centerAngleMarka, embedMm, embossMm, dynZScale, charGapTopMm, 0, widthScaleTop, maxSpanMarka, stretchTop / 100.0, true, bandMm, 0.0, useTurkishFix, surfaceSampler, -1.0, autoSpread, maxBandTextMm);
                if (LastTextFitNote != null) fullLog(LastTextFitNote);
                if (isDualPlate)
                {
                    LastTextFitNote = null;
                    textBot = GenerateDistributedCylindricalText(botText, fontBot, textHeightBotMm, centerZBotLocal, centerAngleMarka, embedMm, embossMm, dynZScale, charGapBotMm, 0, widthScaleBot, maxSpanMarka, stretchBot / 100.0, true, bandMm, 0.0, useTurkishFix, surfaceSampler, -1.0, autoSpreadBot, maxBandTextMm);
                    if (LastTextFitNote != null) fullLog(LastTextFitNote);
                }
            }
            else
            {
                const double maxSpanIsimli = 275.0;
                const double centerAngleIsimli = 237.5;
                LastTextFitNote = null;
                textTop = GenerateDistributedCylindricalText(topText, fontTop, textHeightTopMm, centerZTopLocal, centerAngleIsimli, embedMm, embossMm, dynZScale, charGapTopMm, 0, widthScaleTop, maxSpanIsimli, stretchTop / 100.0, false, 0.0, 0.0, useTurkishFix, surfaceSampler, -1.0, autoSpread, maxBandTextMm);
                if (LastTextFitNote != null) fullLog(LastTextFitNote);
                if (isDualPlate)
                {
                    LastTextFitNote = null;
                    textBot = GenerateDistributedCylindricalText(botText, fontBot, textHeightBotMm, centerZBotLocal, centerAngleIsimli, embedMm, embossMm, dynZScale, charGapBotMm, 0, widthScaleBot, maxSpanIsimli, stretchBot / 100.0, false, 0.0, 0.0, useTurkishFix, surfaceSampler, -1.0, autoSpreadBot, maxBandTextMm);
                    if (LastTextFitNote != null) fullLog(LastTextFitNote);
                }
            }

            double zMinTop = double.MaxValue, zMaxTop = double.MinValue;
            foreach (var v in textTop.Vertices) { if (v.z < zMinTop) zMinTop = v.z; if (v.z > zMaxTop) zMaxTop = v.z; }
            fullLog(string.Format("  -> DEBUG textTop Z bounds: min={0:F3}, max={1:F3}, center={2:F3}", zMinTop, zMaxTop, (zMinTop + zMaxTop) * 0.5));
            fullLog(string.Format("  -> Üst Yazı '{0}': {1} köşe, {2} üçgen", topText, textTop.Vertices.Count, textTop.Triangles.Count));
            if (textBot != null)
            {
                double zMinBot = double.MaxValue, zMaxBot = double.MinValue;
                foreach (var v in textBot.Vertices) { if (v.z < zMinBot) zMinBot = v.z; if (v.z > zMaxBot) zMaxBot = v.z; }
                fullLog(string.Format("  -> DEBUG textBot Z bounds: min={0:F3}, max={1:F3}, center={2:F3}", zMinBot, zMaxBot, (zMinBot + zMaxBot) * 0.5));
                fullLog(string.Format("  -> Alt Yazı '{0}': {1} köşe, {2} üçgen", botText, textBot.Vertices.Count, textBot.Triangles.Count));
            }

            // Setup temporary build directory
            fullLog(isDualPlate ? "[4/5] Multi-plate (Çift Tabla) 3MF proje yapısı inşa ediliyor..." : "[4/5] Tek tabla (Düz Renk) 3MF proje yapısı inşa ediliyor...");
            string tempDir = Path.Combine(Path.GetTempPath(), "pigeon_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(tempDir);

            using (ZipArchive zip = ZipFile.OpenRead(backup3mf))
            {
                foreach (var e in zip.Entries)
                {
                    if (string.IsNullOrEmpty(e.Name) || e.FullName.EndsWith("/") || e.FullName.EndsWith(@"\"))
                        continue;
                    if (e.FullName.StartsWith("3D/Objects/", StringComparison.OrdinalIgnoreCase) ||
                        e.FullName.StartsWith("3D/_rels/", StringComparison.OrdinalIgnoreCase))
                        continue;

                    string destPath = Path.Combine(tempDir, e.FullName.Replace('/', Path.DirectorySeparatorChar));
                    Directory.CreateDirectory(Path.GetDirectoryName(destPath));
                    e.ExtractToFile(destPath, true);
                }
            }

            // Write 3D/3dmodel.model: Object 1=ring_whole, 2=ring_cift_renk, 4=text_top, 5=text_bot, 6=Plate1, 7=Plate2
            string model3DPath = Path.Combine(tempDir, "3D", "3dmodel.model");
            using (StreamWriter sw = new StreamWriter(model3DPath, false, Encoding.UTF8))
            {
                sw.WriteLine("<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
                sw.WriteLine("<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">");
                sw.WriteLine(" <metadata name=\"Application\">Snapmaker_Orca-1.10.1</metadata>");
                sw.WriteLine(" <metadata name=\"Snapmaker_Orca:3mfVersion\">1</metadata>");
                sw.WriteLine(string.Format(" <metadata name=\"PigeonRingConfig\">{0}</metadata>", System.Net.WebUtility.HtmlEncode(currentConfig.ToJson())));
                sw.WriteLine(" <resources>");

                // Object 1: ring_whole (Tabla 1, düz renk gövde, boyasız)
                // Object 2: ring_cift_renk (Tabla 2, alt/üst şerit boyalı tek parça gövde - sadece çift renk tablada)
                WriteRingObject(sw, 1, wholeRing, null);
                if (twoColorRing != null)
                    WriteRingObject(sw, 2, twoColorRing, twoColorPaint);

                // Object 4: text_top
                sw.WriteLine("  <object id=\"4\" type=\"model\">");
                sw.WriteLine("   <mesh>");
                sw.WriteLine("    <vertices>");
                foreach (var v in textTop.Vertices)
                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "     <vertex x=\"{0:F6}\" y=\"{1:F6}\" z=\"{2:F6}\"/>", v.x, v.y, v.z));
                sw.WriteLine("    </vertices>");
                sw.WriteLine("    <triangles>");
                foreach (var t in textTop.Triangles)
                    sw.WriteLine(string.Format("     <triangle v1=\"{0}\" v2=\"{1}\" v3=\"{2}\"/>", t.v1, t.v2, t.v3));
                sw.WriteLine("    </triangles>");
                sw.WriteLine("   </mesh>");
                sw.WriteLine("  </object>");

                // Object 5: text_bot (yalnızca çift tablada)
                if (textBot != null)
                {
                    sw.WriteLine("  <object id=\"5\" type=\"model\">");
                    sw.WriteLine("   <mesh>");
                    sw.WriteLine("    <vertices>");
                    foreach (var v in textBot.Vertices)
                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "     <vertex x=\"{0:F6}\" y=\"{1:F6}\" z=\"{2:F6}\"/>", v.x, v.y, v.z));
                    sw.WriteLine("    </vertices>");
                    sw.WriteLine("    <triangles>");
                    foreach (var t in textBot.Triangles)
                        sw.WriteLine(string.Format("     <triangle v1=\"{0}\" v2=\"{1}\" v3=\"{2}\"/>", t.v1, t.v2, t.v3));
                    sw.WriteLine("    </triangles>");
                    sw.WriteLine("   </mesh>");
                    sw.WriteLine("  </object>");
                }

                string compTransStr = isMarkaTipi
                    ? "1 0 0 0 1 0 0 0 1 0 0 0"
                    : string.Format(CultureInfo.InvariantCulture, "1 0 0 0 1 0 0 0 1 -0.237974882 -0.0705842972 {0:F9}", compTz);

                // Object 6: Assembly (Tabla 1 - Düz Renk, Tek Parça Gövde)
                sw.WriteLine("  <object id=\"6\" type=\"model\">");
                sw.WriteLine("   <components>");
                sw.WriteLine(string.Format("    <component objectid=\"1\" transform=\"{0}\"/>", compTransStr));
                sw.WriteLine(string.Format("    <component objectid=\"4\" transform=\"{0}\"/>", compTransStr));
                if (textBot != null)
                    sw.WriteLine(string.Format("    <component objectid=\"5\" transform=\"{0}\"/>", compTransStr));
                sw.WriteLine("   </components>");
                sw.WriteLine("  </object>");

                // Object 7: Assembly (Tabla 2 - Çift Renk Gövde)
                if (isDualPlate)
                {
                    sw.WriteLine("  <object id=\"7\" type=\"model\">");
                    sw.WriteLine("   <components>");
                    sw.WriteLine(string.Format("    <component objectid=\"{0}\" transform=\"{1}\"/>", plate2RingId, compTransStr));
                    sw.WriteLine(string.Format("    <component objectid=\"4\" transform=\"{0}\"/>", compTransStr));
                    if (textBot != null)
                        sw.WriteLine(string.Format("    <component objectid=\"5\" transform=\"{0}\"/>", compTransStr));
                    sw.WriteLine("   </components>");
                    sw.WriteLine("  </object>");
                }
                sw.WriteLine(" </resources>");

                // Build Section: Tabla 1 (X ~135) ve Tabla 2 (X ~485)
                sw.WriteLine(" <build>");
                double mainXyScale = GetClipXyScale(modelHeightMm);
                if (isMarkaTipi)
                {
                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "  <item objectid=\"6\" transform=\"{0:F8} {1:F9} 0 {2:F9} {0:F8} 0 0 0 {3:F6} 135.5 136.000001 {4:F6}\" printable=\"1\"/>",
                        1.01230882 * mainXyScale, 0.733301334 * mainXyScale, -0.733301334 * mainXyScale, dynZScale, isimPosZ));
                    if (isDualPlate)
                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "  <item objectid=\"7\" transform=\"{0:F8} {1:F9} 0 {2:F9} {0:F8} 0 0 0 {3:F6} 485.5 136.000001 {4:F6}\" printable=\"1\"/>",
                            1.01230882 * mainXyScale, 0.733301334 * mainXyScale, -0.733301334 * mainXyScale, dynZScale, isimPosZ));
                }
                else
                {
                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "  <item objectid=\"6\" transform=\"{0:F17} {1:F17} 0 {2:F17} {0:F17} 0 0 0 {3:F6} 160.40744893373503 135.99137609914587 {4:F8}\" printable=\"1\"/>",
                        0.99526140220630832 * mainXyScale, 0.09723549392239929 * mainXyScale, -0.09723549392239929 * mainXyScale, dynZScale, isimPosZ));
                    if (isDualPlate)
                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "  <item objectid=\"7\" transform=\"{0:F17} {1:F17} 0 {2:F17} {0:F17} 0 0 0 {3:F6} 510.40744893373503 135.99137609914587 {4:F8}\" printable=\"1\"/>",
                            0.99526140220630832 * mainXyScale, 0.09723549392239929 * mainXyScale, -0.09723549392239929 * mainXyScale, dynZScale, isimPosZ));
                }
                sw.WriteLine(" </build>");
                sw.WriteLine("</model>");
            }

            // Update Metadata/model_settings.config
            StringBuilder fmapSb = new StringBuilder();
            for (int fi = 1; fi <= palette.Colors.Count; fi++) { if (fi > 1) fmapSb.Append(" "); fmapSb.Append(fi); }
            string fmapStr = fmapSb.ToString();

            string modelSettingsPath = Path.Combine(tempDir, "Metadata", "model_settings.config");
            using (StreamWriter sw = new StreamWriter(modelSettingsPath, false, Encoding.UTF8))
            {
                sw.WriteLine("<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
                sw.WriteLine("<config>");

                // Object 6: Tabla 1 - Düz Renk
                sw.WriteLine("  <object id=\"6\">");
                sw.WriteLine(string.Format("    <metadata key=\"name\" value=\"{0}_DuzRenk\"/>", isMarkaTipi ? "MarkaTipi" : "PigeonRing"));
                sw.WriteLine("    <part id=\"1\" subtype=\"normal_part\">");
                sw.WriteLine("      <metadata key=\"name\" value=\"ring_whole\"/>");
                sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", palette.FlatBgExt));
                sw.WriteLine("    </part>");
                sw.WriteLine("    <part id=\"4\" subtype=\"normal_part\">");
                sw.WriteLine("      <metadata key=\"name\" value=\"text_top\"/>");
                sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", palette.FlatTextExt));
                sw.WriteLine("    </part>");
                if (textBot != null)
                {
                    sw.WriteLine("    <part id=\"5\" subtype=\"normal_part\">");
                    sw.WriteLine("      <metadata key=\"name\" value=\"text_bot\"/>");
                    sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", palette.FlatTextExt));
                    sw.WriteLine("    </part>");
                }
                sw.WriteLine("  </object>");

                // Object 7: Tabla 2 - Çift Renk Gövde (Alt şerit DualBotExt + Üst şerit DualTopExt; Üst yazı Alt Şerit, Alt yazı Üst Şerit renginde)
                if (isDualPlate)
                {
                    sw.WriteLine("  <object id=\"7\">");
                    sw.WriteLine(string.Format("    <metadata key=\"name\" value=\"{0}_CiftRenk\"/>", isMarkaTipi ? "MarkaTipi" : "PigeonRing"));
                    sw.WriteLine(string.Format("    <part id=\"{0}\" subtype=\"normal_part\">", plate2RingId));
                    sw.WriteLine(string.Format("      <metadata key=\"name\" value=\"{0}\"/>", twoColorPaint != null ? "ring_cift_renk" : "ring_whole"));
                    sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", palette.DualBotExt));
                    sw.WriteLine("    </part>");
                    sw.WriteLine("    <part id=\"4\" subtype=\"normal_part\">");
                    sw.WriteLine("      <metadata key=\"name\" value=\"text_top\"/>");
                    sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", hasExplicitDualText ? palette.DualTextExt : palette.DualBotExt));
                    sw.WriteLine("    </part>");
                    if (textBot != null)
                    {
                        sw.WriteLine("    <part id=\"5\" subtype=\"normal_part\">");
                        sw.WriteLine("      <metadata key=\"name\" value=\"text_bot\"/>");
                        sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", hasExplicitDualText ? palette.DualTextExt : palette.DualTopExt));
                        sw.WriteLine("    </part>");
                    }
                    sw.WriteLine("  </object>");
                }

                sw.WriteLine("  <plate>");
                sw.WriteLine("    <metadata key=\"plater_id\" value=\"1\"/>");
                sw.WriteLine("    <metadata key=\"plater_name\" value=\"1-Duz Renk\"/>");
                sw.WriteLine("    <metadata key=\"locked\" value=\"false\"/>");
                sw.WriteLine(string.Format("    <metadata key=\"filament_maps\" value=\"{0}\"/>", fmapStr));
                sw.WriteLine("    <metadata key=\"thumbnail_file\" value=\"Metadata/plate_1.png\"/>");
                sw.WriteLine("    <metadata key=\"top_file\" value=\"Metadata/top_1.png\"/>");
                sw.WriteLine("    <metadata key=\"pick_file\" value=\"Metadata/pick_1.png\"/>");
                sw.WriteLine("    <model_instance>");
                sw.WriteLine("      <metadata key=\"object_id\" value=\"6\"/>");
                sw.WriteLine("      <metadata key=\"instance_id\" value=\"0\"/>");
                sw.WriteLine("      <metadata key=\"identify_id\" value=\"444\"/>");
                sw.WriteLine("    </model_instance>");
                sw.WriteLine("  </plate>");

                if (isDualPlate)
                {
                    sw.WriteLine("  <plate>");
                    sw.WriteLine("    <metadata key=\"plater_id\" value=\"2\"/>");
                    sw.WriteLine("    <metadata key=\"plater_name\" value=\"2-Cift Renk\"/>");
                    sw.WriteLine("    <metadata key=\"locked\" value=\"false\"/>");
                    sw.WriteLine(string.Format("    <metadata key=\"filament_maps\" value=\"{0}\"/>", fmapStr));
                    sw.WriteLine("    <metadata key=\"thumbnail_file\" value=\"Metadata/plate_1.png\"/>");
                    sw.WriteLine("    <metadata key=\"top_file\" value=\"Metadata/top_1.png\"/>");
                    sw.WriteLine("    <metadata key=\"pick_file\" value=\"Metadata/pick_1.png\"/>");
                    sw.WriteLine("    <model_instance>");
                    sw.WriteLine("      <metadata key=\"object_id\" value=\"7\"/>");
                    sw.WriteLine("      <metadata key=\"instance_id\" value=\"0\"/>");
                    sw.WriteLine("      <metadata key=\"identify_id\" value=\"445\"/>");
                    sw.WriteLine("    </model_instance>");
                    sw.WriteLine("  </plate>");
                }

                sw.WriteLine("  <assemble>");
                if (isMarkaTipi)
                {
                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "   <assemble_item object_id=\"6\" instance_id=\"0\" transform=\"1.01230882 0.733301334 0 -0.733301334 1.01230882 0 0 0 {0:F6} 135.5 136.000001 {1:F6}\" offset=\"0 0 0\" />", dynZScale, isimPosZ));
                    if (isDualPlate)
                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "   <assemble_item object_id=\"7\" instance_id=\"0\" transform=\"1.01230882 0.733301334 0 -0.733301334 1.01230882 0 0 0 {0:F6} 485.5 136.000001 {1:F6}\" offset=\"0 0 0\" />", dynZScale, isimPosZ));
                }
                else
                {
                    sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "   <assemble_item object_id=\"6\" instance_id=\"0\" transform=\"0.99526140220630832 0.09723549392239929 0 -0.09723549392239929 0.99526140220630832 0 0 0 {0:F6} 160.40744893373503 135.99137609914587 {1:F8}\" offset=\"0 4.7683715799999999e-07 0\" />", dynZScale, isimPosZ));
                    if (isDualPlate)
                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "   <assemble_item object_id=\"7\" instance_id=\"0\" transform=\"0.99526140220630832 0.09723549392239929 0 -0.09723549392239929 0.99526140220630832 0 0 0 {0:F6} 510.40744893373503 135.99137609914587 {1:F8}\" offset=\"0 4.7683715799999999e-07 0\" />", dynZScale, isimPosZ));
                }
                sw.WriteLine("  </assemble>");
                sw.WriteLine("</config>");
            }

            // Apply optimal process/project/filament/machine settings inside 3MF
            ApplyProjectSlicingSettings(tempDir, output3mf, matType, speedProfile, layerHeight, palette, fullLog, noBrim);

            // Save embedded JSON metadata in Metadata/pigeon_ring_config.json
            string configJsonPath = Path.Combine(tempDir, "Metadata", "pigeon_ring_config.json");
            File.WriteAllText(configJsonPath, currentConfig.ToJson(), Encoding.UTF8);

            // Clean relations and ensure root _rels/.rels
            string rootRelsPath = Path.Combine(tempDir, "_rels", ".rels");
            Directory.CreateDirectory(Path.GetDirectoryName(rootRelsPath));
            using (StreamWriter sw = new StreamWriter(rootRelsPath, false, Encoding.UTF8))
            {
                sw.WriteLine("<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
                sw.WriteLine("<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">");
                sw.WriteLine(" <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel-1\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>");
                sw.WriteLine("</Relationships>");
            }

            // 3MF içine özel fontları göm
            try
            {
                string metaFontsDir = Path.Combine(tempDir, "Metadata", "Fonts");
                string topFontFile = FontManager.GetFontFilePath(fontTop);
                if (!string.IsNullOrEmpty(topFontFile) && File.Exists(topFontFile))
                {
                    Directory.CreateDirectory(metaFontsDir);
                    string dest = Path.Combine(metaFontsDir, Path.GetFileName(topFontFile));
                    File.Copy(topFontFile, dest, true);
                    fullLog(string.Format("  -> Özel font 3MF içine gömüldü: {0}", Path.GetFileName(topFontFile)));
                }
                string botFontFile = FontManager.GetFontFilePath(fontBot);
                if (!string.IsNullOrEmpty(botFontFile) && File.Exists(botFontFile))
                {
                    Directory.CreateDirectory(metaFontsDir);
                    string dest = Path.Combine(metaFontsDir, Path.GetFileName(botFontFile));
                    if (!File.Exists(dest))
                    {
                        File.Copy(botFontFile, dest, true);
                        fullLog(string.Format("  -> Özel font 3MF içine gömüldü: {0}", Path.GetFileName(botFontFile)));
                    }
                }
            }
            catch { }

            // Pack into final 3MF archive
            CleanResidualMetadata(tempDir);

            if (File.Exists(output3mf)) File.Delete(output3mf);
            CreateZipArchive(tempDir, output3mf);

            // Save companion _bilgi.txt next to the .3mf file
            try
            {
                string infoPath = Path.Combine(Path.GetDirectoryName(output3mf), Path.GetFileNameWithoutExtension(output3mf) + "_bilgi.txt");
                File.WriteAllText(infoPath, currentConfig.ToReportText(Path.GetFileName(output3mf)), Encoding.UTF8);
                fullLog(string.Format("Ayar ve Bilgi Raporu Kaydedildi: {0}", Path.GetFileName(infoPath)));
            }
            catch (Exception exInfo)
            {
                fullLog("Bilgi raporu kaydedilemedi: " + exInfo.Message);
            }

            // Cleanup temp dir
            try { Directory.Delete(tempDir, true); } catch { }

            fullLog(string.Format("BAŞARILI: '{0}' çift tablalı projesi kusursuz şekilde üretildi!\n", output3mf));
            return true;
        }
        catch (Exception ex)
        {
            fullLog(string.Format("KRİTİK HATA: {0}\n{1}", ex.Message, ex.StackTrace));
            return false;
        }
    }

    public static bool ExecuteGeneration(string topText, string botText, string backup3mf, string output3mf, 
                                         double embossMm, double embedMm, 
                                         string fontTop, string fontBot, 
                                         double textHeightMm, double charGapMm, double widthScale,
                                         Action<string> log, string material = "PLA",
                                         string color1Hex = "#FFFF00", string color2Hex = "#FF0000")
    {
        return ExecuteGeneration(topText, botText, backup3mf, output3mf, embossMm, embedMm, fontTop, fontBot, textHeightMm, textHeightMm, charGapMm, charGapMm, widthScale, widthScale, log, material, color1Hex, color2Hex);
    }

    public static bool ExecuteGeneration(string topText, string botText, string backup3mf, string output3mf, 
                                         double embossMm, double embedMm, 
                                         string fontName, double textHeightMm, double charGapMm, double widthScale,
                                         Action<string> log, string material = "PLA",
                                         string color1Hex = "#FFFF00", string color2Hex = "#FF0000")
    {
        return ExecuteGeneration(topText, botText, backup3mf, output3mf, embossMm, embedMm, fontName, fontName, textHeightMm, textHeightMm, charGapMm, charGapMm, widthScale, widthScale, log, material, color1Hex, color2Hex);
    }

    public class BasketItem
    {
        public GeneratorMode Mode = GeneratorMode.IsimliKlips;
        public bool IsTwoColorBody = false;
        public double ModelHeightMm = 9.00;
        public string TopText = "";
        public string BotText = "";
        public string FontTop = "Poppins";
        public string FontBot = "Poppins";
        public double TextHeightTop = 3.50;
        public double TextHeightBot = 3.55;
        public double CharGapTop = 0.00;
        public double CharGapBot = 0.00;
        public double BoldnessTop = 0.00;
        public double BoldnessBot = 0.00;
        public double StretchTop = 100.0;
        public double StretchBot = 100.0;
        public bool UseTurkishFix = false;
        public bool AutoSpread = false;

        public int SeqStart = 1;
        public int SeqEnd = 10;
        public bool SeqIncludeGender = false;
        public List<string> SeqCustomLabels;
        public string SeqFont = "Trebuchet MS";
        public double SeqHeight = 7.00;
        public double SeqGap = 0.00;
        public double SeqBoldness = 0.00;
        public double SeqStretch = 100.0;

        public double EmbossMm = 0.20;
        public double EmbedMm = 0.60;
        public double ChamferDeg = 0.0;
        public string Material = "PLA";
        public string SpeedProfile = "fast";
        public bool NoBrim = false;
        public double LayerHeight = 0.12;

        public string Color1Hex = "#DC2626";
        public string Color2Hex = "#FFFFFF";
        public string Color3Hex = "#FFFFFF";
        public string ColorLabel = "Kırmızı / Beyaz";
        public int Quantity = 1;

        public string SummaryLine()
        {
            string hTag = (Math.Abs(ModelHeightMm - 9.0) > 0.05) ? string.Format(CultureInfo.InvariantCulture, " {0:0.##}mm", ModelHeightMm) : "";
            string tip = (IsTwoColorBody ? "Çift Renk" : "Düz") + hTag;
            if (Mode == GeneratorMode.SiraliKlips)
            {
                if (SeqCustomLabels != null && SeqCustomLabels.Count > 0)
                {
                    string joined = string.Join(",", SeqCustomLabels);
                    if (joined.Length > 18) joined = joined.Substring(0, 15) + "...";
                    return string.Format("[Sıralı {0}] {1} | {2} | {3} set", tip, joined, ColorLabel, Quantity);
                }
                if (SeqStart > SeqEnd && !string.IsNullOrEmpty(TopText))
                    return string.Format("[Sıralı {0}] {1} | {2} | {3} ad.", tip, TopText, ColorLabel, Quantity);
                string rng = string.Format("{0:D2}-{1:D2}{2}", SeqStart, SeqEnd, SeqIncludeGender ? "+D/E" : "");
                return string.Format("[Sıralı {0}] {1} | {2} | {3} set", tip, rng, ColorLabel, Quantity);
            }
            string modTag = (Mode == GeneratorMode.MarkaTipi) ? "Marka" : "İsimli";
            return string.Format("[{0} {1}] {2} | {3} | {4} ad.", modTag, tip, TopText, ColorLabel, Quantity);
        }
    }

    /// <summary>Önizleme için üçgen listesi: P (üçgen başına 9 float, mm), C (üçgen başına ARGB).</summary>
    public class PreviewMesh
    {
        public float[] P;
        public int[] C;
        public int[] Obj;   // isteğe bağlı: üçgenin nesne numarası (tıklayarak seçme için)
        public int Count { get { return C == null ? 0 : C.Length; } }
    }

    public class ProjectPreview
    {
        public List<string> Names = new List<string>();
        public List<int> PlateOf = new List<int>();
        public List<PreviewMesh> Meshes = new List<PreviewMesh>();
        public int Plates = 1;
        public string[] FilamentHex = new string[0];
    }

    private static double[] Parse3mfTransform(string s)
    {
        double[] m = { 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0 };
        if (string.IsNullOrEmpty(s)) return m;
        string[] parts = s.Split(new[] { ' ', '\t', '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
        if (parts.Length != 12) return m;
        for (int i = 0; i < 12; i++) m[i] = double.Parse(parts[i], CultureInfo.InvariantCulture);
        return m;
    }

    // 3MF satır vektörü kuralı: p' = p * M + t
    private static void Apply3mf(double[] m, double x, double y, double z, out double ox, out double oy, out double oz)
    {
        ox = x * m[0] + y * m[3] + z * m[6] + m[9];
        oy = x * m[1] + y * m[4] + z * m[7] + m[10];
        oz = x * m[2] + y * m[5] + z * m[8] + m[11];
    }

    private static int PaintCodeToExtruder(string code)
    {
        if (string.IsNullOrEmpty(code)) return 0;
        if (code == "4") return 1;
        if (code == "8") return 2;
        if (code == "0C" || code == "C") return 3;
        if (code == "10") return 4;
        if (code.Length == 2 && code[1] == 'C')
        {
            int v;
            if (int.TryParse(code.Substring(0, 1), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out v)) return v + 3;
        }
        return 0;
    }

    private class Pv3mfMesh { public List<float> V = new List<float>(); public List<int> T = new List<int>(); public List<string> P = new List<string>(); }

    /// <summary>Programın yazdığı 3MF'i okuyup her yerleştirilmiş nesneyi renkli üçgenlere çevirir.</summary>
    public static ProjectPreview LoadProjectPreview(string path)
    {
        ProjectPreview pp = new ProjectPreview();
        string modelXml = null, settingsXml = null, projectJson = null;
        using (ZipArchive zip = ZipFile.OpenRead(path))
        {
            Func<string, string> read = n =>
            {
                var e = zip.GetEntry(n);
                if (e == null) return null;
                using (StreamReader sr = new StreamReader(e.Open(), Encoding.UTF8)) return sr.ReadToEnd();
            };
            modelXml = read("3D/3dmodel.model");
            settingsXml = read("Metadata/model_settings.config");
            projectJson = read("Metadata/project_settings.config");
        }
        if (modelXml == null) throw new InvalidOperationException("3D/3dmodel.model bulunamadı.");

        // Filament renkleri
        List<string> fil = new List<string>();
        if (projectJson != null)
        {
            var fm = System.Text.RegularExpressions.Regex.Match(projectJson, "\"filament_colour\"\\s*:\\s*\\[(.*?)\\]", System.Text.RegularExpressions.RegexOptions.Singleline);
            if (fm.Success)
                foreach (System.Text.RegularExpressions.Match h in System.Text.RegularExpressions.Regex.Matches(fm.Groups[1].Value, "\"(#[0-9A-Fa-f]{6})"))
                    fil.Add(h.Groups[1].Value);
        }
        pp.FilamentHex = fil.ToArray();
        int[] filArgb = new int[Math.Max(1, fil.Count)];
        for (int i = 0; i < fil.Count; i++) filArgb[i] = ColorTranslator.FromHtml(fil[i]).ToArgb();
        if (fil.Count == 0) filArgb[0] = Color.Silver.ToArgb();

        // model_settings: nesne adı, parça extruder'ları, tablalar
        Dictionary<string, string> objName = new Dictionary<string, string>();
        Dictionary<string, int> objExt = new Dictionary<string, int>();
        Dictionary<string, Dictionary<string, int>> partExt = new Dictionary<string, Dictionary<string, int>>();
        Dictionary<string, int> objPlate = new Dictionary<string, int>();
        int plateCount = 0;
        if (settingsXml != null)
        {
            XmlDocument doc = new XmlDocument();
            doc.LoadXml(settingsXml);
            foreach (XmlNode o in doc.SelectNodes("/config/object"))
            {
                string id = o.Attributes["id"] != null ? o.Attributes["id"].Value : "";
                foreach (XmlNode md in o.SelectNodes("metadata"))
                {
                    string k = md.Attributes["key"] != null ? md.Attributes["key"].Value : "";
                    string v = md.Attributes["value"] != null ? md.Attributes["value"].Value : "";
                    if (k == "name") objName[id] = v;
                    else if (k == "extruder") { int ex; if (int.TryParse(v, out ex)) objExt[id] = ex; }
                }
                Dictionary<string, int> pe = new Dictionary<string, int>();
                foreach (XmlNode part in o.SelectNodes("part"))
                {
                    string pid = part.Attributes["id"] != null ? part.Attributes["id"].Value : "";
                    XmlNode em = part.SelectSingleNode("metadata[@key='extruder']");
                    int ex;
                    if (em != null && int.TryParse(em.Attributes["value"].Value, out ex)) pe[pid] = ex;
                }
                partExt[id] = pe;
            }
            foreach (XmlNode pl in doc.SelectNodes("/config/plate"))
            {
                foreach (XmlNode mi in pl.SelectNodes("model_instance/metadata[@key='object_id']"))
                    objPlate[mi.Attributes["value"].Value] = plateCount;
                plateCount++;
            }
        }
        pp.Plates = Math.Max(1, plateCount);

        // 3dmodel.model: mesh nesneleri, bileşenler ve yerleşimler
        Dictionary<string, Pv3mfMesh> meshes = new Dictionary<string, Pv3mfMesh>();
        Dictionary<string, List<KeyValuePair<string, double[]>>> comps = new Dictionary<string, List<KeyValuePair<string, double[]>>>();
        List<KeyValuePair<string, double[]>> items = new List<KeyValuePair<string, double[]>>();
        using (XmlReader xr = XmlReader.Create(new StringReader(modelXml), new XmlReaderSettings { IgnoreWhitespace = true, IgnoreComments = true }))
        {
            string curObj = null;
            Pv3mfMesh cur = null;
            while (xr.Read())
            {
                if (xr.NodeType != XmlNodeType.Element) continue;
                switch (xr.LocalName)
                {
                    case "object":
                        curObj = xr.GetAttribute("id"); cur = null;
                        break;
                    case "mesh":
                        cur = new Pv3mfMesh(); meshes[curObj] = cur;
                        break;
                    case "vertex":
                        cur.V.Add(float.Parse(xr.GetAttribute("x"), CultureInfo.InvariantCulture));
                        cur.V.Add(float.Parse(xr.GetAttribute("y"), CultureInfo.InvariantCulture));
                        cur.V.Add(float.Parse(xr.GetAttribute("z"), CultureInfo.InvariantCulture));
                        break;
                    case "triangle":
                        cur.T.Add(int.Parse(xr.GetAttribute("v1"))); cur.T.Add(int.Parse(xr.GetAttribute("v2"))); cur.T.Add(int.Parse(xr.GetAttribute("v3")));
                        cur.P.Add(xr.GetAttribute("paint_color"));
                        break;
                    case "component":
                        if (!comps.ContainsKey(curObj)) comps[curObj] = new List<KeyValuePair<string, double[]>>();
                        comps[curObj].Add(new KeyValuePair<string, double[]>(xr.GetAttribute("objectid"), Parse3mfTransform(xr.GetAttribute("transform"))));
                        break;
                    case "item":
                        items.Add(new KeyValuePair<string, double[]>(xr.GetAttribute("objectid"), Parse3mfTransform(xr.GetAttribute("transform"))));
                        break;
                }
            }
        }

        int plateCols = (int)Math.Ceiling(Math.Sqrt(pp.Plates));
        const double plateStride = 350.0;
        foreach (var it in items)
        {
            string oid = it.Key;
            int plate = objPlate.ContainsKey(oid) ? objPlate[oid] : 0;
            double offX = (plate % plateCols) * plateStride, offY = -(plate / plateCols) * plateStride;
            int defExt = objExt.ContainsKey(oid) ? objExt[oid] : 1;
            List<KeyValuePair<string, double[]>> parts = comps.ContainsKey(oid) ? comps[oid]
                : new List<KeyValuePair<string, double[]>> { new KeyValuePair<string, double[]>(oid, Parse3mfTransform(null)) };

            List<float> P = new List<float>();
            List<int> C = new List<int>();
            foreach (var part in parts)
            {
                Pv3mfMesh m;
                if (!meshes.TryGetValue(part.Key, out m)) continue;
                int ext = defExt;
                Dictionary<string, int> pe;
                if (partExt.TryGetValue(oid, out pe) && pe.ContainsKey(part.Key)) ext = pe[part.Key];
                int nv = m.V.Count / 3;
                float[] w = new float[nv * 3];
                for (int v = 0; v < nv; v++)
                {
                    double x1, y1, z1, x2, y2, z2;
                    Apply3mf(part.Value, m.V[v * 3], m.V[v * 3 + 1], m.V[v * 3 + 2], out x1, out y1, out z1);
                    Apply3mf(it.Value, x1, y1, z1, out x2, out y2, out z2);
                    w[v * 3] = (float)(x2 - offX); w[v * 3 + 1] = (float)(y2 - offY); w[v * 3 + 2] = (float)z2;
                }
                for (int t = 0; t < m.P.Count; t++)
                {
                    for (int j = 0; j < 3; j++)
                    {
                        int vi = m.T[t * 3 + j];
                        P.Add(w[vi * 3]); P.Add(w[vi * 3 + 1]); P.Add(w[vi * 3 + 2]);
                    }
                    int e = PaintCodeToExtruder(m.P[t]);
                    if (e == 0) e = ext;
                    C.Add(filArgb[Math.Max(0, Math.Min(filArgb.Length - 1, e - 1))]);
                }
            }
            pp.Names.Add(objName.ContainsKey(oid) ? objName[oid] : "Nesne " + oid);
            pp.PlateOf.Add(plate);
            pp.Meshes.Add(new PreviewMesh { P = P.ToArray(), C = C.ToArray() });
        }
        return pp;
    }

    /// <summary>Bir tablanın tüm nesnelerini tek modelde birleştirir (tabla zemini dahil). Obj: üçgenin nesne numarası, zemin -1.</summary>
    public static PreviewMesh BuildPlatePreview(ProjectPreview pp, int plate, double bedMm)
    {
        int total = 2;
        for (int i = 0; i < pp.Meshes.Count; i++) if (pp.PlateOf[i] == plate) total += pp.Meshes[i].Count;
        PreviewMesh pm = new PreviewMesh { P = new float[total * 9], C = new int[total], Obj = new int[total] };
        float b = (float)bedMm;
        float[] bed = { 0, 0, -0.05f, b, 0, -0.05f, b, b, -0.05f, 0, 0, -0.05f, b, b, -0.05f, 0, b, -0.05f };
        Array.Copy(bed, pm.P, 18);
        pm.C[0] = pm.C[1] = Color.FromArgb(205, 211, 220).ToArgb();
        pm.Obj[0] = pm.Obj[1] = -1;
        int k = 2;
        for (int i = 0; i < pp.Meshes.Count; i++)
        {
            if (pp.PlateOf[i] != plate) continue;
            PreviewMesh m = pp.Meshes[i];
            Array.Copy(m.P, 0, pm.P, k * 9, m.P.Length);
            Array.Copy(m.C, 0, pm.C, k, m.C.Length);
            for (int t = 0; t < m.Count; t++) pm.Obj[k + t] = i;
            k += m.Count;
        }
        return pm;
    }

    public static string PaintCodeForExtruder(int ext)
    {
        if (ext == 1) return "4";
        if (ext == 2) return "8";
        if (ext == 3) return "0C";
        if (ext == 4) return "1C";
        return "8";
    }

    public static bool ExecuteBasketGeneration(List<BasketItem> items, string backup3mf, string output3mf, Action<string> log)
    {
        Action<string> fullLog = s => { if (log != null) log(s); };
        try
        {
            if (items == null || items.Count == 0) { fullLog("HATA: Sepet boş."); return false; }
            if (!File.Exists(backup3mf)) { fullLog("HATA: Şablon bulunamadı: " + backup3mf); return false; }

            List<string> palette = new List<string>();
            Func<string, int> getSlot = hex =>
            {
                string norm = string.IsNullOrEmpty(hex) ? "#FFFFFF" : hex.Trim().ToUpperInvariant();
                int idx = palette.IndexOf(norm);
                if (idx < 0) { palette.Add(norm); idx = palette.Count - 1; }
                return idx + 1;
            };
            foreach (var it in items)
            {
                getSlot(it.Color1Hex);
                getSlot(it.Color2Hex);
                if ((it.IsTwoColorBody || it.Mode == GeneratorMode.SiraliKlips) &&
                    !string.IsNullOrEmpty(it.Color3Hex) &&
                    !string.Equals(it.Color3Hex, "CROSS", StringComparison.OrdinalIgnoreCase))
                    getSlot(it.Color3Hex);
            }
            if (palette.Count > 4)
            {
                fullLog(string.Format("HATA: Sepette {0} farklı renk var ({1}). Snapmaker U1 en fazla 4 renk destekler.",
                    palette.Count, string.Join(", ", palette.ToArray())));
                return false;
            }
            if (palette.Count < 2) palette.Add("#FFFFFF");
            int nColors = palette.Count;

            BasketItem first = items[0];
            bool isPlaPlus = IsPlaPlusMaterial(first.Material);
            bool isPetgFast = string.Equals(first.Material, "PETG HIZLI", StringComparison.OrdinalIgnoreCase);
            bool isPla = isPlaPlus || string.Equals(first.Material, "PLA", StringComparison.OrdinalIgnoreCase);
            bool effNoBrim = first.NoBrim || !isPla;
            string matType = isPlaPlus ? "PLA (3 Duvar)" : (isPla ? "PLA" : (isPetgFast ? "PETG HIZLI" : "PETG"));
            string slicerFilType = isPla ? "PLA" : "PETG";
            bool isFastSpeed = !string.Equals(first.SpeedProfile, "slow", StringComparison.OrdinalIgnoreCase);

            fullLog(string.Format("=== SEPETTEN TEK 3MF ÜRETİMİ BAŞLATILDI ({0} kalem, {1} renk) ===", items.Count, nColors));

            string clipBak = backup3mf;
            if (string.IsNullOrEmpty(clipBak) || !File.Exists(clipBak) || Path.GetFileName(clipBak).IndexOf("MARKA_TIPI", StringComparison.OrdinalIgnoreCase) >= 0)
            {
                string defClip = GetDefaultBakPath("BOS_KLIPS_9MM.3mf.bak");
                if (File.Exists(defClip)) clipBak = defClip;
            }
            string ringXml = null;
            using (ZipArchive zip = ZipFile.OpenRead(clipBak))
            {
                var ringEntry = zip.GetEntry("3D/Objects/BOS_KLIPS_9MM_1.model") ?? zip.GetEntry("3D/Objects/PETG_1.model");
                if (ringEntry == null)
                {
                    foreach (var e in zip.Entries)
                        if (e.FullName.StartsWith("3D/Objects/", StringComparison.OrdinalIgnoreCase) && e.FullName.EndsWith(".model", StringComparison.OrdinalIgnoreCase)) { ringEntry = e; break; }
                }
                if (ringEntry != null)
                    using (var sr = new StreamReader(ringEntry.Open(), Encoding.UTF8)) ringXml = sr.ReadToEnd();
            }
            if (string.IsNullOrEmpty(ringXml)) { fullLog("HATA: Şablon halka verisi okunamadı."); return false; }

            SolidMesh wholeRing = ParseMeshFromModelXml(ringXml);
            {
                int movedLock = RelaxClipLockGeometry(wholeRing, 1.0);
                if (movedLock > 0)
                    fullLog(string.Format("  -> Kilit geçme toleransı rahatlatıldı ({0} köşe, ~0.40 mm boşluk).", movedLock));
            }
            double origMinZ = double.MaxValue, origMaxZ = double.MinValue;
            foreach (var v in wholeRing.Vertices) { if (v.z < origMinZ) origMinZ = v.z; if (v.z > origMaxZ) origMaxZ = v.z; }
            double origH = (origMaxZ > origMinZ) ? (origMaxZ - origMinZ) : 9.000;
            double splitZ = (origMinZ + origMaxZ) * 0.5;
            double zHalfLocal = origH * 0.5;
            double centerZTopLocal = splitZ + zHalfLocal * 0.5;
            double centerZBotLocal = splitZ - zHalfLocal * 0.5;
            double compTz = -0.616014361;
            RingSurfaceSampler surfaceSampler = new RingSurfaceSampler(wholeRing, 0.0, -0.2754);

            bool hasAnyMarka = false;
            foreach (var bi in items) if (bi.Mode == GeneratorMode.MarkaTipi) { hasAnyMarka = true; break; }
            SolidMesh wholeRingMarka = null;
            RingSurfaceSampler surfaceSamplerMarka = null;
            double origMinZMarka = -4.0, origHMarka = 8.0, splitZMarka = 0.0, centerZTopMarka = 2.0, centerZBotMarka = -2.0;
            if (hasAnyMarka)
            {
                string markaBak = GetDefaultBakPath("MARKA_TIPI.3mf.bak");
                if (File.Exists(markaBak))
                {
                    string mXml = null;
                    using (ZipArchive mzip = ZipFile.OpenRead(markaBak))
                    {
                        var mEntry = mzip.GetEntry("3D/Objects/ring_marka_body.model");
                        if (mEntry == null)
                        {
                            foreach (var e in mzip.Entries)
                                if (e.FullName.StartsWith("3D/Objects/", StringComparison.OrdinalIgnoreCase) && e.FullName.EndsWith(".model", StringComparison.OrdinalIgnoreCase)) { mEntry = e; break; }
                        }
                        if (mEntry != null)
                            using (var sr = new StreamReader(mEntry.Open(), Encoding.UTF8)) mXml = sr.ReadToEnd();
                    }
                    if (!string.IsNullOrEmpty(mXml))
                    {
                        wholeRingMarka = ParseMeshFromModelXml(mXml);
                        double mMin = double.MaxValue, mMax = double.MinValue;
                        foreach (var v in wholeRingMarka.Vertices) { if (v.z < mMin) mMin = v.z; if (v.z > mMax) mMax = v.z; }
                        origMinZMarka = mMin;
                        origHMarka = (mMax > mMin) ? (mMax - mMin) : 8.000;
                        splitZMarka = (mMin + mMax) * 0.5;
                        centerZTopMarka = splitZMarka + origHMarka * 0.25;
                        centerZBotMarka = splitZMarka - origHMarka * 0.25;
                        surfaceSamplerMarka = new RingSurfaceSampler(wholeRingMarka, 0.0, 0.0);
                    }
                }
                if (wholeRingMarka == null)
                {
                    fullLog("HATA: Marka Tipi silindir şablonu (MARKA_TIPI.3mf.bak) okunamadı.");
                    return false;
                }
            }

            Dictionary<string, int> ringObjIds = new Dictionary<string, int>();
            List<SolidMesh> allMeshes = new List<SolidMesh>();
            List<List<string>> allPaints = new List<List<string>>();

            ringObjIds["K|"] = 1;
            allMeshes.Add(wholeRing);
            allPaints.Add(null);

            if (wholeRingMarka != null)
            {
                int mBaseOid = allMeshes.Count + 1;
                ringObjIds["M|"] = mBaseOid;
                allMeshes.Add(wholeRingMarka);
                allPaints.Add(null);
            }

            Func<string, bool, int> ensureRingObject = (paintCode, isMarkaRing) =>
            {
                string key = (isMarkaRing ? "M|" : "K|") + (paintCode ?? "");
                int existing;
                if (ringObjIds.TryGetValue(key, out existing)) return existing;
                SolidMesh srcRing = (isMarkaRing && wholeRingMarka != null) ? wholeRingMarka : wholeRing;
                List<string> p;
                SolidMesh m = BuildTwoColorBody(srcRing, out p, paintCode);
                int oid = allMeshes.Count + 1;
                ringObjIds[key] = oid;
                allMeshes.Add(m);
                allPaints.Add(p);
                return oid;
            };

            Dictionary<string, int> textCache = new Dictionary<string, int>();
            Func<string, string, double, double, double, double, double, double, double, double, double, double, bool, bool, bool, int> ensureText =
                (txt, fn, hMm, zLoc, cAng, emb, embs, itemDynZScale, maxBandMm, gap, bold, str, isMarka, trFix, aSpread) =>
                {
                    string key = string.Format(CultureInfo.InvariantCulture, "{0}|{1}|{2:F2}|{3:F3}|{4:F4}|{5:F2}|{6:F2}|{7:F2}|{8:F2}|{9:F1}|{10}|{11}|{12}",
                        txt, fn, hMm, zLoc, itemDynZScale, emb, embs, gap, bold, str, isMarka, trFix, aSpread);
                    int oid;
                    if (textCache.TryGetValue(key, out oid)) return oid;
                    double maxSpan = isMarka ? 310.0 : 275.0;
                    RingSurfaceSampler useSampler = (isMarka && surfaceSamplerMarka != null) ? surfaceSamplerMarka : surfaceSampler;
                    SolidMesh tm = GenerateDistributedCylindricalText(txt, fn, hMm, zLoc, cAng, emb, embs, itemDynZScale,
                        gap, 0, bold, maxSpan, str / 100.0, isMarka, isMarka ? 4.50 : 0.0, 0.0, trFix, useSampler, -1.0, aSpread, maxBandMm);
                    oid = allMeshes.Count + 1;
                    textCache[key] = oid;
                    allMeshes.Add(tm);
                    allPaints.Add(null);
                    return oid;
                };

            List<int> expandedInstanceAssIds = new List<int>();
            List<double> expandedItemHeights = new List<double>();
            List<bool> expandedItemIsMarka = new List<bool>();
            List<string> assNames = new List<string>();
            List<bool> assIsMarka = new List<bool>();
            List<List<int>> assPartIds = new List<List<int>>();
            List<List<string>> assPartNames = new List<List<string>>();
            List<List<int>> assPartExts = new List<List<int>>();
            List<int> assIds = new List<int>();
            int nextAssId = 1000;

            foreach (var it in items)
            {
                bool isMarkaItem = (it.Mode == GeneratorMode.MarkaTipi);
                double itemOrigH = isMarkaItem ? origHMarka : origH;
                double itemH = NormalizeModelHeightMm(it.ModelHeightMm);
                double itemDynZScale = itemH / itemOrigH;
                double maxBandMm = ComputeSafeMaxTextMm(itemH);
                bool effTwoColor = it.IsTwoColorBody && itemH > 5.0;

                int slot1 = getSlot(it.Color1Hex);
                int slot2 = getSlot(it.Color2Hex);
                bool isCrossText = string.Equals(it.Color3Hex, "CROSS", StringComparison.OrdinalIgnoreCase);
                int slot3 = (!string.IsNullOrEmpty(it.Color3Hex) && !isCrossText) ? getSlot(it.Color3Hex) : slot2;
                int ringOid = effTwoColor ? ensureRingObject(PaintCodeForExtruder(slot2), isMarkaItem) : (isMarkaItem ? ringObjIds["M|"] : 1);

                if (it.Mode == GeneratorMode.SiraliKlips)
                {
                    List<string> labels = new List<string>();
                    if (it.SeqCustomLabels != null && it.SeqCustomLabels.Count > 0)
                        labels.AddRange(it.SeqCustomLabels);
                    else if (it.SeqStart > it.SeqEnd && !string.IsNullOrEmpty(it.TopText))
                        labels.Add(it.TopText);
                    else
                    {
                        for (int n = it.SeqStart; n <= it.SeqEnd; n++) labels.Add(n.ToString("D2"));
                        if (it.SeqIncludeGender) { labels.Add("DİŞİ"); labels.Add("ERKEK"); }
                    }
                    double effSeqH = Math.Min(itemH, it.SeqHeight);
                    foreach (string lbl in labels)
                    {
                        int tOid = ensureText(lbl, it.SeqFont, effSeqH, splitZ, 237.5, it.EmbedMm, it.EmbossMm, itemDynZScale, maxBandMm, it.SeqGap, it.SeqBoldness, it.SeqStretch, false, true, it.AutoSpread);
                        int aid = nextAssId++;
                        assIds.Add(aid);
                        assIsMarka.Add(false);
                        assNames.Add("Klips_" + MakeSafeFileName(lbl));
                        assPartIds.Add(new List<int> { ringOid, tOid });
                        assPartNames.Add(new List<string> { effTwoColor ? "ring_cift_renk" : "ring_whole", "text_" + MakeSafeFileName(lbl) });
                        assPartExts.Add(new List<int> { slot1, slot3 });
                        for (int q = 0; q < Math.Max(1, it.Quantity); q++) { expandedInstanceAssIds.Add(aid); expandedItemHeights.Add(itemH); expandedItemIsMarka.Add(false); }
                    }
                }
                else
                {
                    double cAng = isMarkaItem ? 234.082 : 237.5;
                    double zTopLoc = isMarkaItem ? centerZTopMarka : centerZTopLocal;
                    double zBotLoc = isMarkaItem ? centerZBotMarka : centerZBotLocal;
                    if (!effTwoColor && isMarkaItem && itemH <= 5.0) zTopLoc = splitZMarka;
                    int tTopOid = ensureText(it.TopText, it.FontTop, it.TextHeightTop, zTopLoc, cAng, it.EmbedMm, it.EmbossMm, itemDynZScale, maxBandMm, it.CharGapTop, it.BoldnessTop, it.StretchTop, isMarkaItem, it.UseTurkishFix, it.AutoSpread);
                    int aid = nextAssId++;
                    assIds.Add(aid);
                    assIsMarka.Add(isMarkaItem);
                    assNames.Add((isMarkaItem ? "Marka_" : "Klips_") + MakeSafeFileName(it.TopText) + "_" + (effTwoColor ? "Cift" : "Duz"));
                    if (!effTwoColor && itemH <= 5.0 && string.IsNullOrEmpty(it.BotText))
                    {
                        assPartIds.Add(new List<int> { ringOid, tTopOid });
                        assPartNames.Add(new List<string> { "ring_whole", "text_top" });
                        assPartExts.Add(new List<int> { slot1, slot2 });
                    }
                    else
                    {
                        int tBotOid = ensureText(it.BotText, it.FontBot, it.TextHeightBot, zBotLoc, cAng, it.EmbedMm, it.EmbossMm, itemDynZScale, maxBandMm, it.CharGapBot, it.BoldnessBot, it.StretchBot, isMarkaItem, it.UseTurkishFix, it.AutoSpread);
                        assPartIds.Add(new List<int> { ringOid, tTopOid, tBotOid });
                        assPartNames.Add(new List<string> { effTwoColor ? "ring_cift_renk" : "ring_whole", "text_top", "text_bot" });
                        assPartExts.Add(new List<int> {
                            slot1,
                            effTwoColor ? (isCrossText ? slot1 : slot3) : slot2,
                            effTwoColor ? (isCrossText ? slot2 : slot3) : slot2
                        });
                    }
                    for (int q = 0; q < Math.Max(1, it.Quantity); q++) { expandedInstanceAssIds.Add(aid); expandedItemHeights.Add(itemH); expandedItemIsMarka.Add(isMarkaItem); }
                }
            }

            string tempDir = Path.Combine(Path.GetTempPath(), "pigeon_basket_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(tempDir);
            using (ZipArchive zip = ZipFile.OpenRead(clipBak))
            {
                foreach (var e in zip.Entries)
                {
                    if (string.IsNullOrEmpty(e.Name) || e.FullName.EndsWith("/") || e.FullName.EndsWith(@"\")) continue;
                    if (e.FullName.StartsWith("3D/Objects/", StringComparison.OrdinalIgnoreCase) || e.FullName.StartsWith("3D/_rels/", StringComparison.OrdinalIgnoreCase)) continue;
                    string destPath = Path.Combine(tempDir, e.FullName.Replace('/', Path.DirectorySeparatorChar));
                    Directory.CreateDirectory(Path.GetDirectoryName(destPath));
                    e.ExtractToFile(destPath, true);
                }
            }

            string compTransStrClip = string.Format(CultureInfo.InvariantCulture, "1 0 0 0 1 0 0 0 1 -0.237974882 -0.0705842972 {0:F9}", compTz);
            string compTransStrMarka = "1 0 0 0 1 0 0 0 1 0 0 0";
            const int perPlateMax = 144;
            int totalItems = expandedInstanceAssIds.Count;
            int totalPlates = Math.Max(1, (totalItems + perPlateMax - 1) / perPlateMax);

            List<string> itemTransforms = new List<string>();
            List<int> itemPlates = new List<int>();
            for (int idx = 0; idx < totalItems; idx++)
            {
                int plateIdx = idx / perPlateMax;
                int localIdx = idx % perPlateMax;
                int colInPlate = localIdx % 12;
                int rowInPlate = localIdx / 12;

                int plateCol = plateIdx % 5;
                int plateRow = plateIdx / 5;
                double plateCenterX = plateCol * 324.0 + 160.407449;
                double plateCenterY = -plateRow * 324.0 + 135.991376;

                int colsUsed = Math.Min(12, totalItems - plateIdx * perPlateMax);
                int rowsUsed = (Math.Min(perPlateMax, totalItems - plateIdx * perPlateMax) + 11) / 12;
                double posX = plateCenterX + (colInPlate - (colsUsed - 1) * 0.5) * 14.4;
                double posY = plateCenterY + ((rowsUsed - 1) * 0.5 - rowInPlate) * 14.8;

                double itemXyScale = GetClipXyScale(expandedItemHeights[idx]);
                if (expandedItemIsMarka[idx])
                {
                    double itemDynZScale = expandedItemHeights[idx] / origHMarka;
                    double itemPosZ = -origMinZMarka * itemDynZScale;
                    itemTransforms.Add(string.Format(CultureInfo.InvariantCulture,
                        "{0:F8} {1:F9} 0 {2:F9} {0:F8} 0 0 0 {3:F6} {4:F6} {5:F6} {6:F6}",
                        1.01230882 * itemXyScale, 0.733301334 * itemXyScale, -0.733301334 * itemXyScale, itemDynZScale, posX, posY, itemPosZ));
                }
                else
                {
                    double itemDynZScale = expandedItemHeights[idx] / origH;
                    double itemPosZ = -(origMinZ + compTz) * itemDynZScale;
                    itemTransforms.Add(string.Format(CultureInfo.InvariantCulture,
                        "{0:F17} {1:F17} 0 {2:F17} {0:F17} 0 0 0 {3:F6} {4:F6} {5:F6} {6:F8}",
                        0.99526140220630832 * itemXyScale, 0.09723549392239929 * itemXyScale, -0.09723549392239929 * itemXyScale, itemDynZScale, posX, posY, itemPosZ));
                }
                itemPlates.Add(plateIdx + 1);
            }

            string model3DPath = Path.Combine(tempDir, "3D", "3dmodel.model");
            using (StreamWriter sw = new StreamWriter(model3DPath, false, Encoding.UTF8))
            {
                sw.WriteLine("<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
                sw.WriteLine("<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">");
                sw.WriteLine(" <metadata name=\"Application\">Snapmaker_Orca-1.10.1</metadata>");
                sw.WriteLine(" <metadata name=\"Snapmaker_Orca:3mfVersion\">1</metadata>");
                sw.WriteLine(" <resources>");
                for (int i = 0; i < allMeshes.Count; i++)
                    WriteRingObject(sw, i + 1, allMeshes[i], allPaints[i]);

                for (int i = 0; i < assIds.Count; i++)
                {
                    string cTrans = assIsMarka[i] ? compTransStrMarka : compTransStrClip;
                    sw.WriteLine(string.Format("  <object id=\"{0}\" type=\"model\">", assIds[i]));
                    sw.WriteLine("   <components>");
                    foreach (int pid in assPartIds[i])
                        sw.WriteLine(string.Format("    <component objectid=\"{0}\" transform=\"{1}\"/>", pid, cTrans));
                    sw.WriteLine("   </components>");
                    sw.WriteLine("  </object>");
                }
                sw.WriteLine(" </resources>");
                sw.WriteLine(" <build>");
                for (int idx = 0; idx < totalItems; idx++)
                    sw.WriteLine(string.Format("  <item objectid=\"{0}\" transform=\"{1}\" printable=\"1\"/>", expandedInstanceAssIds[idx], itemTransforms[idx]));
                sw.WriteLine(" </build>");
                sw.WriteLine("</model>");
            }

            string modelSettingsPath = Path.Combine(tempDir, "Metadata", "model_settings.config");
            using (StreamWriter sw = new StreamWriter(modelSettingsPath, false, Encoding.UTF8))
            {
                sw.WriteLine("<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
                sw.WriteLine("<config>");
                for (int i = 0; i < assIds.Count; i++)
                {
                    sw.WriteLine(string.Format("  <object id=\"{0}\">", assIds[i]));
                    sw.WriteLine(string.Format("    <metadata key=\"name\" value=\"{0}\"/>", assNames[i]));
                    for (int p = 0; p < assPartIds[i].Count; p++)
                    {
                        sw.WriteLine(string.Format("    <part id=\"{0}\" subtype=\"normal_part\">", assPartIds[i][p]));
                        sw.WriteLine(string.Format("      <metadata key=\"name\" value=\"{0}\"/>", assPartNames[i][p]));
                        sw.WriteLine(string.Format("      <metadata key=\"extruder\" value=\"{0}\"/>", assPartExts[i][p]));
                        sw.WriteLine("    </part>");
                    }
                    sw.WriteLine("  </object>");
                }
                StringBuilder fmap = new StringBuilder();
                for (int s = 1; s <= nColors; s++) { if (s > 1) fmap.Append(" "); fmap.Append(s); }

                Dictionary<int, int> instCounters = new Dictionary<int, int>();
                List<int> expandedInstNums = new List<int>();
                for (int idx = 0; idx < totalItems; idx++)
                {
                    int aid = expandedInstanceAssIds[idx];
                    int cur = 0;
                    instCounters.TryGetValue(aid, out cur);
                    expandedInstNums.Add(cur);
                    instCounters[aid] = cur + 1;
                }

                for (int p = 1; p <= totalPlates; p++)
                {
                    sw.WriteLine("  <plate>");
                    sw.WriteLine(string.Format("    <metadata key=\"plater_id\" value=\"{0}\"/>", p));
                    sw.WriteLine(string.Format("    <metadata key=\"plater_name\" value=\"Sepet-Tabla-{0}\"/>", p));
                    sw.WriteLine("    <metadata key=\"locked\" value=\"false\"/>");
                    sw.WriteLine(string.Format("    <metadata key=\"filament_maps\" value=\"{0}\"/>", fmap.ToString()));
                    sw.WriteLine("    <metadata key=\"thumbnail_file\" value=\"Metadata/plate_1.png\"/>");
                    sw.WriteLine("    <metadata key=\"top_file\" value=\"Metadata/top_1.png\"/>");
                    sw.WriteLine("    <metadata key=\"pick_file\" value=\"Metadata/pick_1.png\"/>");
                    for (int idx = 0; idx < totalItems; idx++)
                    {
                        if (itemPlates[idx] != p) continue;
                        sw.WriteLine("    <model_instance>");
                        sw.WriteLine(string.Format("      <metadata key=\"object_id\" value=\"{0}\"/>", expandedInstanceAssIds[idx]));
                        sw.WriteLine(string.Format("      <metadata key=\"instance_id\" value=\"{0}\"/>", expandedInstNums[idx]));
                        sw.WriteLine(string.Format("      <metadata key=\"identify_id\" value=\"{0}\"/>", 1000 + idx));
                        sw.WriteLine("    </model_instance>");
                    }
                    sw.WriteLine("  </plate>");
                }
                sw.WriteLine("  <assemble>");
                for (int idx = 0; idx < totalItems; idx++)
                {
                    sw.WriteLine(string.Format("   <assemble_item object_id=\"{0}\" instance_id=\"{1}\" transform=\"{2}\" offset=\"0 0 0\" />",
                        expandedInstanceAssIds[idx], expandedInstNums[idx], itemTransforms[idx]));
                }
                sw.WriteLine("  </assemble>");
                sw.WriteLine("</config>");
            }

            string[] slotProfileNames = new string[nColors];
            string[] slotNormTemps = new string[nColors];
            string[] slotInitTemps = new string[nColors];
            for (int i = 0; i < nColors; i++)
            {
                string colHex = (i < palette.Count) ? palette[i] : "#FFFFFF";
                ResolveSlotTempAndProfile(matType, output3mf, colHex, out slotInitTemps[i], out slotNormTemps[i], out slotProfileNames[i]);
            }

            string filProfileName = slotProfileNames[0];
            string inheritsFil = isPla ? "Generic PLA" : "Generic PETG";
            string wallLoops = "3";
            string nozzleTemp = slotNormTemps[0];
            string nozzleInitialTemp = slotInitTemps[0];
            string rangeHigh = isPla ? "230" : "265";
            string rangeLow = isPla ? "190" : "220";
            string bedTemp = isPla ? ((isFastSpeed && !first.NoBrim) ? "65" : (first.NoBrim ? "65" : "60")) : "75";
            string bedInitialTemp = isPla ? "65" : "80";
            string fanMin = isPlaPlus ? "50" : (isPla ? "100" : (isPetgFast ? "15" : "10"));
            string fanMax = isPlaPlus ? "65" : (isPla ? "100" : (isPetgFast ? "35" : "30"));
            string maxVolSpeed = isPla ? "16" : (isPetgFast ? "15" : "12");
            bool effFastSpeed = isFastSpeed;
            double effLayerH = (first.LayerHeight > 0.05) ? first.LayerHeight : (isPetgFast ? 0.16 : 0.12);
            string layerHStr = effLayerH.ToString("F2", CultureInfo.InvariantCulture);
            string procInherits = "fdm_process_U1_" + layerHStr;
            string btmShell = (effLayerH >= 0.15) ? "4" : "5";
            string topShell = (Math.Abs(effLayerH - 0.16) < 0.01) ? "6" : "5";
            string topThick = (effLayerH >= 0.15) ? "1.0" : "0.6";
            string outerWallSpd = effFastSpeed ? (isPetgFast ? "105" : "80") : "30";
            string smallPerimSpd = effFastSpeed ? (isPetgFast ? "65" : "50") : "20";
            string procName = effFastSpeed
                ? string.Format("{0}mm Standard @Snapmaker U1 (0.4 nozzle)", layerHStr)
                : string.Format("{0}mm Color Mixing @Snapmaker U1 (0.4 nozzle)", layerHStr);

            Func<string, string[]> repN = v => { string[] a = new string[nColors]; for (int i = 0; i < nColors; i++) a[i] = v; return a; };

            string projPath = Path.Combine(tempDir, "Metadata", "project_settings.config");
            if (File.Exists(projPath))
            {
                string json = File.ReadAllText(projPath, Encoding.UTF8);
                json = SetJsonVal(json, "print_settings_id", procName);
                json = SetJsonVal(json, "name", procName);
                json = SetJsonVal(json, "inherits", procInherits);
                json = SetJsonVal(json, "layer_height", layerHStr);
                json = SetJsonVal(json, "initial_layer_print_height", "0.20");
                json = SetJsonVal(json, "bottom_shell_layers", btmShell);
                json = SetJsonVal(json, "top_shell_layers", topShell);
                json = SetJsonVal(json, "top_shell_thickness", topThick);
                json = SetJsonVal(json, "support_top_z_distance", layerHStr);
                json = SetJsonVal(json, "support_bottom_z_distance", layerHStr);
                json = SetJsonVal(json, "wall_generator", "classic");
                json = SetJsonVal(json, "detect_thin_wall", "0");
                json = SetJsonVal(json, "enable_arc_fitting", "0");
                json = SetJsonVal(json, "wall_loops", wallLoops);
                json = SetJsonVal(json, "outer_wall_speed", outerWallSpd);
                json = SetJsonVal(json, "small_perimeter_speed", smallPerimSpd);
                json = SetJsonVal(json, "brim_type", effNoBrim ? "no_brim" : "outer_only");
                json = SetJsonVal(json, "brim_width", effNoBrim ? "0" : "2");
                if (isPla && first.NoBrim)
                {
                    json = SetJsonVal(json, "initial_layer_speed", "16");
                    json = SetJsonVal(json, "initial_layer_infill_speed", "22");
                    json = SetJsonVal(json, "auxiliary_fan", "0");
                }
                json = SetJsonVal(json, "brim_object_gap", "0.14");
                json = EnsureProcessDiffSettings(json);
                json = SetJsonVal(json, "enable_auto_brim", "0");
                json = SetJsonVal(json, "reduce_crossing_wall", "1");
                json = SetJsonVal(json, "wipe_on_loops", "1");
                json = ApplyU1PrimeTowerProcessSettings(json, false, isPla);
                json = ApplyU1PrimeTowerMachineSettings(json);
                json = ApplyU1PrimeTowerFilamentSettings(json, nColors, isPla);
                json = SetJsonArray(json, "wipe_tower_x", repN("25"));
                json = SetJsonArray(json, "wipe_tower_y", repN("195"));

                json = SetJsonArray(json, "filament_colour", palette.ToArray());
                json = SetJsonArray(json, "filament_type", repN(slicerFilType));
                json = SetJsonArray(json, "filament_settings_id", slotProfileNames);
                json = SetJsonArray(json, "nozzle_temperature", slotNormTemps);
                json = SetJsonArray(json, "nozzle_temperature_initial_layer", slotInitTemps);
                json = SetJsonArray(json, "nozzle_temperature_range_high", repN(rangeHigh));
                json = SetJsonArray(json, "nozzle_temperature_range_low", repN(rangeLow));
                json = SetJsonArray(json, "hot_plate_temp", repN(bedTemp));
                json = SetJsonArray(json, "hot_plate_temp_initial_layer", repN(bedInitialTemp));
                json = SetJsonArray(json, "textured_plate_temp", repN(bedTemp));
                json = SetJsonArray(json, "textured_plate_temp_initial_layer", repN(bedInitialTemp));
                json = SetJsonArray(json, "filament_max_volumetric_speed", repN(maxVolSpeed));
                json = SetJsonArray(json, "fan_min_speed", repN(fanMin));
                json = SetJsonArray(json, "fan_max_speed", repN(fanMax));
                json = SetJsonArray(json, "filament_flow_ratio", repN("0.93"));
                json = SetJsonArray(json, "filament_retraction_length", repN("1.0"));
                json = SetJsonArray(json, "filament_retraction_speed", repN("45"));
                json = SetJsonArray(json, "filament_deretraction_speed", repN("40"));
                json = SetJsonArray(json, "filament_retract_when_changing_layer", repN("1"));
                json = SetJsonArray(json, "filament_wipe", repN("1"));
                json = SetJsonArray(json, "filament_wipe_distance", repN("3"));
                json = SetJsonArray(json, "retraction_length", repN("1.0"));
                json = SetJsonArray(json, "wipe_distance", repN("3"));
                json = SetJsonArray(json, "z_hop", repN("0"));

                string[] fmat = new string[nColors * nColors];
                for (int r = 0; r < nColors; r++)
                    for (int c = 0; c < nColors; c++)
                        fmat[r * nColors + c] = (r == c) ? "0" : "240";
                json = SetJsonArray(json, "flush_volumes_matrix", fmat);
                json = SetJsonArray(json, "flush_volumes_vector", repN("240"));
                json = SetJsonArray(json, "wiping_volumes_extruders", repN("240"));
                File.WriteAllText(projPath, json, Encoding.UTF8);
            }

            string fil1Path = Path.Combine(tempDir, "Metadata", "filament_settings_1.config");
            if (File.Exists(fil1Path))
            {
                string fjsonBase = File.ReadAllText(fil1Path, Encoding.UTF8);
                fjsonBase = SetJsonVal(fjsonBase, "from", "project");
                fjsonBase = SetJsonVal(fjsonBase, "inherits", inheritsFil);
                fjsonBase = SetJsonArray(fjsonBase, "filament_type", slicerFilType);
                fjsonBase = SetJsonArray(fjsonBase, "hot_plate_temp", bedTemp);
                fjsonBase = SetJsonArray(fjsonBase, "hot_plate_temp_initial_layer", bedInitialTemp);
                fjsonBase = SetJsonArray(fjsonBase, "textured_plate_temp", bedTemp);
                fjsonBase = SetJsonArray(fjsonBase, "textured_plate_temp_initial_layer", bedInitialTemp);
                fjsonBase = SetJsonArray(fjsonBase, "fan_min_speed", fanMin);
                fjsonBase = SetJsonArray(fjsonBase, "fan_max_speed", fanMax);
                fjsonBase = SetJsonArray(fjsonBase, "filament_flow_ratio", "0.93");
                fjsonBase = SetJsonArray(fjsonBase, "filament_retraction_length", "1.0");
                fjsonBase = SetJsonArray(fjsonBase, "filament_wipe_distance", "3");
                fjsonBase = ApplyU1PrimeTowerFilamentSettings(fjsonBase, 1, isPla);
                for (int s = 1; s <= nColors; s++)
                {
                    string fjson = SetJsonArray(fjsonBase, "filament_settings_id", slotProfileNames[s - 1]);
                    fjson = SetJsonVal(fjson, "name", slotProfileNames[s - 1]);
                    fjson = SetJsonArray(fjson, "nozzle_temperature", slotNormTemps[s - 1]);
                    fjson = SetJsonArray(fjson, "nozzle_temperature_initial_layer", slotInitTemps[s - 1]);
                    File.WriteAllText(Path.Combine(tempDir, "Metadata", string.Format("filament_settings_{0}.config", s)), fjson, Encoding.UTF8);
                }
                for (int s = nColors + 1; s <= 4; s++)
                {
                    string extra = Path.Combine(tempDir, "Metadata", string.Format("filament_settings_{0}.config", s));
                    if (File.Exists(extra)) File.Delete(extra);
                }
            }

            string procPath = Path.Combine(tempDir, "Metadata", "process_settings_1.config");
            if (File.Exists(procPath))
            {
                string pjson = File.ReadAllText(procPath, Encoding.UTF8);
                pjson = SetJsonVal(pjson, "name", procName);
                pjson = SetJsonVal(pjson, "print_settings_id", procName);
                pjson = SetJsonVal(pjson, "from", "project");
                pjson = SetJsonVal(pjson, "inherits", procInherits);
                pjson = SetJsonVal(pjson, "layer_height", layerHStr);
                pjson = SetJsonVal(pjson, "initial_layer_print_height", "0.20");
                pjson = SetJsonVal(pjson, "bottom_shell_layers", btmShell);
                pjson = SetJsonVal(pjson, "top_shell_layers", topShell);
                pjson = SetJsonVal(pjson, "top_shell_thickness", topThick);
                pjson = SetJsonVal(pjson, "support_top_z_distance", layerHStr);
                pjson = SetJsonVal(pjson, "support_bottom_z_distance", layerHStr);
                pjson = SetJsonVal(pjson, "wall_generator", "classic");
                pjson = SetJsonVal(pjson, "detect_thin_wall", "0");
                pjson = SetJsonVal(pjson, "wall_loops", wallLoops);
                pjson = SetJsonVal(pjson, "outer_wall_speed", outerWallSpd);
                pjson = SetJsonVal(pjson, "small_perimeter_speed", smallPerimSpd);
                pjson = SetJsonVal(pjson, "brim_type", effNoBrim ? "no_brim" : "outer_only");
                pjson = SetJsonVal(pjson, "brim_width", effNoBrim ? "0" : "2");
                if (isPla && first.NoBrim)
                {
                    pjson = SetJsonVal(pjson, "initial_layer_speed", "16");
                    pjson = SetJsonVal(pjson, "initial_layer_infill_speed", "22");
                }
                pjson = SetJsonVal(pjson, "enable_auto_brim", "0");
                pjson = SetJsonVal(pjson, "prime_tower_brim_width", isPla ? "5" : "0");
                pjson = SetJsonVal(pjson, "prime_tower_brim_chamfer", isPla ? "1" : "0");
                pjson = SetJsonVal(pjson, "prime_tower_brim_chamfer_max_width", isPla ? "4" : "0");
                pjson = EnsureProcessDiffSettings(pjson);
                File.WriteAllText(procPath, pjson, Encoding.UTF8);
            }

            // Toplu .3mf dosyalarının "Yükle" ile tekrar açılabilmesi için config ve sepet listesini göm
            try
            {
                RingConfig bCfg = new RingConfig
                {
                    Mode = first.Mode,
                    TopText = first.TopText ?? "",
                    BotText = first.BotText ?? "",
                    FontTop = first.FontTop ?? "Trebuchet MS",
                    FontBot = first.FontBot ?? "Trebuchet MS",
                    TextHeightTopMm = first.TextHeightTop,
                    TextHeightBotMm = first.TextHeightBot,
                    CharGapTopMm = first.CharGapTop,
                    CharGapBotMm = first.CharGapBot,
                    WidthScaleTop = first.BoldnessTop,
                    WidthScaleBot = first.BoldnessBot,
                    StretchTop = first.StretchTop,
                    StretchBot = first.StretchBot,
                    UseSoftG = first.UseTurkishFix,
                    StartNum = first.SeqStart,
                    EndNum = first.SeqEnd,
                    IncludeGender = first.SeqIncludeGender,
                    SeqFont = first.SeqFont ?? "Trebuchet MS",
                    SeqTextHeightMm = first.SeqHeight,
                    SeqCharGapMm = first.SeqGap,
                    SeqWidthScale = first.SeqBoldness,
                    SeqStretch = first.SeqStretch,
                    SeqLayerHeight = effLayerH,
                    EmbossMm = first.EmbossMm,
                    EmbedMm = first.EmbedMm,
                    OverhangChamferDeg = first.ChamferDeg,
                    ModelHeightMm = NormalizeModelHeightMm(first.ModelHeightMm),
                    Material = matType,
                    SpeedProfile = isFastSpeed ? "fast" : "slow",
                    NoBrim = effNoBrim,
                    FlatBgColorHex = first.IsTwoColorBody ? "#18181B" : (first.Color1Hex ?? "#18181B"),
                    FlatTextColorHex = first.IsTwoColorBody ? "#FFFFFF" : (first.Color2Hex ?? "#FFFFFF"),
                    DualBotColorHex = first.IsTwoColorBody ? (first.Color1Hex ?? "#EAB308") : "#EAB308",
                    DualTopColorHex = first.IsTwoColorBody ? (first.Color2Hex ?? "#DC2626") : "#DC2626",
                    DualTextColorHex = first.Color3Hex ?? "#18181B",
                    CreatedDate = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss")
                };
                File.WriteAllText(Path.Combine(tempDir, "Metadata", "pigeon_ring_config.json"), bCfg.ToJson(), Encoding.UTF8);
                File.WriteAllText(Path.Combine(tempDir, "Metadata", "pigeon_basket.txt"), MainForm.SerializeBasketItems(items), Encoding.UTF8);
            }
            catch { }

            if (File.Exists(output3mf)) File.Delete(output3mf);
            CreateZipArchive(tempDir, output3mf);
            try { Directory.Delete(tempDir, true); } catch { }

            fullLog(string.Format("BAŞARILI: '{0}' sepet projesi üretildi ({1} klips, {2} tabla, {3} renk).", output3mf, totalItems, totalPlates, nColors));
            return true;
        }
        catch (Exception ex)
        {
            fullLog("HATA (Sepet): " + ex.Message);
            return false;
        }
    }

    private static string SetJsonVal(string json, string key, string val)
    {
        string pattern = string.Format("\"{0}\"\\s*:\\s*(\"[^\"]*\"|\\[[^\\]]*\\]|[0-9\\.]+|true|false)", key);
        var match = System.Text.RegularExpressions.Regex.Match(json, pattern);
        if (match.Success)
        {
            string matchedVal = match.Groups[1].Value.Trim();
            string replacement;
            if (matchedVal.StartsWith("["))
            {
                var count = System.Text.RegularExpressions.Regex.Matches(matchedVal, "\"[^\"]*\"|[-0-9\\.]+").Count;
                if (count <= 1)
                {
                    replacement = string.Format("\"{0}\": [\n        \"{1}\"\n    ]", key, val);
                }
                else
                {
                    StringBuilder sb = new StringBuilder();
                    sb.Append("[\n");
                    for (int i = 0; i < count; i++)
                    {
                        sb.Append("        \"").Append(val).Append("\"");
                        if (i < count - 1) sb.Append(",");
                        sb.Append("\n");
                    }
                    sb.Append("    ]");
                    replacement = string.Format("\"{0}\": {1}", key, sb.ToString());
                }
            }
            else
            {
                replacement = string.Format("\"{0}\": \"{1}\"", key, val);
            }
            return json.Substring(0, match.Index) + replacement + json.Substring(match.Index + match.Length);
        }
        else
        {
            int idx = json.LastIndexOf('}');
            if (idx > 0)
            {
                return json.Substring(0, idx) + ",\n  \"" + key + "\": \"" + val + "\"\n}";
            }
            return json;
        }
    }

    private static string SetJsonArray(string json, string key, params string[] values)
    {
        StringBuilder sb = new StringBuilder();
        sb.Append("[\n");
        for (int i = 0; i < values.Length; i++)
        {
            sb.Append("        \"").Append(values[i]).Append("\"");
            if (i < values.Length - 1) sb.Append(",");
            sb.Append("\n");
        }
        sb.Append("    ]");
        string pattern = string.Format("\"{0}\"\\s*:\\s*\\[[^\\]]*\\]", key);
        string replacement = string.Format("\"{0}\": {1}", key, sb.ToString());
        if (System.Text.RegularExpressions.Regex.IsMatch(json, pattern))
        {
            return System.Text.RegularExpressions.Regex.Replace(json, pattern, replacement);
        }
        else
        {
            int idx = json.LastIndexOf('}');
            if (idx > 0)
            {
                return json.Substring(0, idx) + ",\n  \"" + key + "\": " + sb.ToString() + "\n}";
            }
            return json;
        }
    }

    private static string RemoveJsonKey(string json, string key)
    {
        // Removes "key": <value> where value is string, array, object, number, bool, or null.
        string pattern = string.Format("\\s*\"{0}\"\\s*:\\s*(\"(?:[^\"\\\\]|\\\\.)*\"|\\[[^\\]]*\\]|\\{{[^\\}}]*\\}}|-?[0-9.]+|true|false|null)\\s*,?", System.Text.RegularExpressions.Regex.Escape(key));
        string result = System.Text.RegularExpressions.Regex.Replace(json, pattern, string.Empty, System.Text.RegularExpressions.RegexOptions.Singleline);
        // Clean up possible trailing comma before closing brace
        result = System.Text.RegularExpressions.Regex.Replace(result, ",(\\s*\\})", "$1");
        return result;
    }

    private static string[] RepeatStr(string val, int count)
    {
        string[] arr = new string[count];
        for (int i = 0; i < count; i++) arr[i] = val;
        return arr;
    }

    private static string ApplyU1PrimeTowerProcessSettings(string json, bool isProcessFileOnly, bool isPla = true)
    {
        if (isProcessFileOnly)
        {
            json = RemoveJsonKey(json, "purge_in_prime_tower");
            json = RemoveJsonKey(json, "timelapse_type");
        }

        json = SetJsonVal(json, "enable_prime_tower", "1");
        json = SetJsonVal(json, "prime_tower_width", "30");
        json = SetJsonVal(json, "prime_tower_brim_width", isPla ? "5" : "0");
        json = SetJsonVal(json, "prime_tower_brim_chamfer", isPla ? "1" : "0");
        json = SetJsonVal(json, "prime_tower_brim_chamfer_max_width", isPla ? "4" : "0");
        json = SetJsonVal(json, "prime_tower_enable_framework", "0");
        json = SetJsonVal(json, "prime_volume", "27");
        json = SetJsonVal(json, "wipe_tower_wall_type", "rib");
        json = SetJsonVal(json, "wipe_tower_extra_rib_length", "8");
        json = SetJsonVal(json, "wipe_tower_rib_width", "8");
        json = SetJsonVal(json, "wipe_tower_cone_angle", "15");
        json = SetJsonVal(json, "wipe_tower_extra_spacing", "120%");
        json = SetJsonVal(json, "wipe_tower_extra_flow", "100%");
        json = SetJsonVal(json, "wipe_tower_fillet_wall", "1");
        json = SetJsonVal(json, "wipe_tower_bridging", "10");
        json = SetJsonVal(json, "wipe_tower_max_purge_speed", "90");
        json = SetJsonVal(json, "wipe_tower_no_sparse_layers", "0");
        json = SetJsonVal(json, "wipe_tower_rotation_angle", "0");
        json = SetJsonVal(json, "wipe_tower_wall_gap", "1");
        json = SetJsonVal(json, "wipe_tower_filament", "0");
        json = SetJsonVal(json, "local_z_wipe_tower_purge_lines", "3");
        json = SetJsonVal(json, "ooze_prevention", "1");
        json = SetJsonVal(json, "flush_into_infill", "0");
        json = SetJsonVal(json, "flush_into_objects", "0");
        json = SetJsonVal(json, "flush_into_support", "0");
        if (!isProcessFileOnly)
            json = SetJsonVal(json, "timelapse_type", "0");
        return json;
    }

    private static string ApplyU1PrimeTowerMachineSettings(string json)
    {
        json = SetJsonVal(json, "purge_in_prime_tower", "0");
        json = SetJsonVal(json, "enable_filament_ramming", "0");
        json = SetJsonVal(json, "ramming_line_width_ratio", "2");
        json = SetJsonVal(json, "ramming_pressure_advance_value", "0.02");
        json = SetJsonArray(json, "retract_length_toolchange", "10", "10", "10", "10");
        json = SetJsonArray(json, "retract_restart_extra_toolchange", "0", "0", "0", "0");
        json = SetJsonArray(json, "z_hop_when_prime", "0", "0", "0", "0");
        return json;
    }

    private static string ApplyU1PrimeTowerFilamentSettings(string json, int count, bool isPla)
    {
        string ramFlow = isPla ? "20" : "15";
        json = SetJsonArray(json, "filament_multitool_ramming", RepeatStr("1", count));
        json = SetJsonArray(json, "filament_multitool_ramming_flow", RepeatStr(ramFlow, count));
        json = SetJsonArray(json, "filament_multitool_ramming_volume", RepeatStr("0.5", count));
        json = SetJsonArray(json, "filament_retract_length_toolchange", RepeatStr("10", count));
        json = SetJsonArray(json, "filament_minimal_purge_on_wipe_tower", RepeatStr("15", count));
        json = SetJsonArray(json, "filament_prime_volume", RepeatStr("45", count));
        json = SetJsonArray(json, "filament_toolchange_delay", RepeatStr("0", count));
        return json;
    }

    private static void CleanResidualMetadata(string tempDir)
    {
        try
        {
            // Remove known Bambu/Orca residual keys from config files
            string[] configFiles = Directory.GetFiles(Path.Combine(tempDir, "Metadata"), "*.config", SearchOption.TopDirectoryOnly);
            string[] residualKeys = new string[] {
                "bbl_calib_mark_logo",
                "bbl_use_printhost",
                "bbl_bed_temperature_gcode"
            };
            foreach (string cfg in configFiles)
            {
                try
                {
                    string json = File.ReadAllText(cfg, Encoding.UTF8);
                    string cleaned = json;
                    foreach (string k in residualKeys) cleaned = RemoveJsonKey(cleaned, k);
                    if (!ReferenceEquals(cleaned, json) && cleaned != json)
                        File.WriteAllText(cfg, cleaned, Encoding.UTF8);
                }
                catch { }
            }

            // Remove residual auxiliary pictures inherited from old Bambu templates
            string[] auxDirs = new string[] {
                Path.Combine(tempDir, "Auxiliaries", "Model Pictures"),
                Path.Combine(tempDir, "Auxiliaries", "Profile Pictures")
            };
            foreach (string d in auxDirs)
            {
                try { if (Directory.Exists(d)) Directory.Delete(d, true); } catch { }
            }
        }
        catch { }
    }

    private static void CreateZipArchive(string sourceDir, string zipPath)
    {
        using (FileStream zipStream = new FileStream(zipPath, FileMode.Create))
        {
            using (ZipArchive archive = new ZipArchive(zipStream, ZipArchiveMode.Create))
            {
                string[] files = Directory.GetFiles(sourceDir, "*", SearchOption.AllDirectories);
                int baseLen = sourceDir.TrimEnd('\\', '/').Length + 1;
                foreach (string f in files)
                {
                    string entryName = f.Substring(baseLen).Replace('\\', '/');
                    archive.CreateEntryFromFile(f, entryName, CompressionLevel.Optimal);
                }
            }
        }
    }

    // 7. WINDOWS FORMS GUI INTERFACE
    // ==========================================
    // 7. HELPER: SAFE FILE NAME, TURKISH LETTERS & PHONE FORMAT
    // ==========================================
    public static string MakeSafeFileName(string name)
    {
        if (string.IsNullOrEmpty(name)) return "Halka";
        char[] invalid = Path.GetInvalidFileNameChars();
        StringBuilder sb = new StringBuilder();
        foreach (char c in name.Trim())
        {
            if (Array.IndexOf(invalid, c) < 0)
                sb.Append(c);
            else
                sb.Append('_');
        }
        string result = sb.ToString().Trim();
        return string.IsNullOrEmpty(result) ? "Halka" : result;
    }

    public static string ConvertToTurkishUpper(string text, bool useTurkishFix = true)
    {
        return ProcessTextWithSoftG(text, useTurkishFix);
    }

    public static string ConvertSpecialTurkishUpperLetters(string text, bool useTurkishFix = true)
    {
        return ProcessTextWithSoftG(text, useTurkishFix);
    }

    public static string FormatPhoneNumber(string input)
    {
        if (string.IsNullOrEmpty(input)) return input;

        string digits = "";
        foreach (char c in input)
        {
            if (char.IsDigit(c)) digits += c;
        }

        if (digits.Length == 0) return input;

        // +90 ile başlamışsa (905064228149 -> 12 hane), 90'ı 0 yap
        if (digits.Length >= 12 && digits.StartsWith("90"))
        {
            digits = "0" + digits.Substring(2);
        }
        // 10 hane ise ve 0 ile başlamıyorsa (5064228149), başına 0 ekle -> 05064228149
        else if (digits.Length == 10 && digits[0] != '0')
        {
            digits = "0" + digits;
        }

        // 11 haneli standart Türkiye cep telefonu: 0000 000 00 00
        if (digits.Length == 11)
        {
            return string.Format("{0} {1} {2} {3}",
                digits.Substring(0, 4),
                digits.Substring(4, 3),
                digits.Substring(7, 2),
                digits.Substring(9, 2));
        }

        // 15 hane ise: 11 hane telefon + 4 hane yıl (örn: 0506 938 19 49 - 2026)
        if (digits.Length == 15)
        {
            return string.Format("{0} {1} {2} {3} - {4}",
                digits.Substring(0, 4),
                digits.Substring(4, 3),
                digits.Substring(7, 2),
                digits.Substring(9, 2),
                digits.Substring(11, 4));
        }

        return input;
    }

    // ==========================================
    public static string GetAppDataDir()
    {
        string dir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "PigeonRingGenerator");
        if (!Directory.Exists(dir))
        {
            try { Directory.CreateDirectory(dir); } catch { }
        }
        return dir;
    }

    private static bool userSettingsMigrated = false;

    public static string GetUserSettingsDir()
    {
        string exeDir = Path.GetDirectoryName(Application.ExecutablePath);
        string dir = Path.Combine(exeDir, "Ayarlar");
        try
        {
            if (!Directory.Exists(dir)) Directory.CreateDirectory(dir);
            if (!userSettingsMigrated)
            {
                userSettingsMigrated = true;
                string legacyDir = GetAppDataDir();
                string[] files = new string[] { "last_settings.json", "combinator_slots.txt", "color_temp_overrides.txt", "print_history.txt" };
                foreach (string fn in files)
                {
                    string src = Path.Combine(legacyDir, fn);
                    string dst = Path.Combine(dir, fn);
                    if (File.Exists(src) && !File.Exists(dst))
                    {
                        try { File.Copy(src, dst, false); } catch { }
                    }
                }
            }
            return dir;
        }
        catch
        {
            return GetAppDataDir();
        }
    }

    public static string GetTemplatesDir()
    {
        string dir = Path.Combine(GetAppDataDir(), "Templates");
        if (!Directory.Exists(dir))
        {
            try { Directory.CreateDirectory(dir); } catch { }
        }
        return dir;
    }

    public static void EnsureEmbeddedTemplatesExtracted()
    {
        try
        {
            var asm = System.Reflection.Assembly.GetExecutingAssembly();
            string tdir = GetTemplatesDir();
            foreach (string resName in asm.GetManifestResourceNames())
            {
                if (resName.EndsWith(".3mf.bak", StringComparison.OrdinalIgnoreCase))
                {
                    string outPath = Path.Combine(tdir, Path.GetFileName(resName));
                    using (var s = asm.GetManifestResourceStream(resName))
                    {
                        if (s == null) continue;
                        if (!File.Exists(outPath) || new FileInfo(outPath).Length != s.Length)
                        {
                            using (var fs = new FileStream(outPath, FileMode.Create, FileAccess.Write))
                            {
                                s.CopyTo(fs);
                            }
                        }
                    }
                }
            }
        }
        catch { }
    }

    // 7.5 FONT MANAGER (ÖZEL & TAŞINABİLİR FONT YÖNETİCİSİ)
    // ==========================================
    public static class FontManager
    {
        private static PrivateFontCollection pfc = new PrivateFontCollection();
        private static Dictionary<string, FontFamily> customFamilies = new Dictionary<string, FontFamily>(StringComparer.OrdinalIgnoreCase);
        private static Dictionary<string, string> customFontFilePaths = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
        private static HashSet<string> loadedFiles = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        private static bool isInitialized = false;

        public static string FontsDirectory
        {
            get
            {
                string dir = Path.Combine(GetAppDataDir(), "Fonts");
                if (!Directory.Exists(dir))
                {
                    try { Directory.CreateDirectory(dir); } catch { }
                }
                return dir;
            }
        }

        public static void EnsureInitialized()
        {
            if (isInitialized) return;
            isInitialized = true;
            ScanAndLoadFonts();
        }

        public static void ScanAndLoadFonts()
        {
            // 1. Gömülü assembly kaynaklarını tara (eğer exe içine gömülmüşse)
            try
            {
                var asm = System.Reflection.Assembly.GetExecutingAssembly();
                foreach (string resName in asm.GetManifestResourceNames())
                {
                    if (resName.EndsWith(".ttf", StringComparison.OrdinalIgnoreCase) || 
                        resName.EndsWith(".otf", StringComparison.OrdinalIgnoreCase))
                    {
                        string targetPath = Path.Combine(FontsDirectory, Path.GetFileName(resName));
                        using (var s = asm.GetManifestResourceStream(resName))
                        {
                            if (s != null && (!File.Exists(targetPath) || new FileInfo(targetPath).Length != s.Length))
                            {
                                using (var fs = new FileStream(targetPath, FileMode.Create, FileAccess.Write))
                                {
                                    s.CopyTo(fs);
                                }
                            }
                        }
                    }
                }
            }
            catch { }

            // 2. Yerel uygulama Fonts klasöründeki (ve varsa .exe yanındaki Fonts) fontları yükle
            string extDir = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "Fonts");
            if (Directory.Exists(extDir))
            {
                foreach (string file in Directory.GetFiles(extDir, "*.*"))
                {
                    if (file.EndsWith(".ttf", StringComparison.OrdinalIgnoreCase) ||
                        file.EndsWith(".otf", StringComparison.OrdinalIgnoreCase))
                        LoadFontFile(file);
                }
            }
            string dir = FontsDirectory;
            if (Directory.Exists(dir))
            {
                string[] files = Directory.GetFiles(dir, "*.*");
                foreach (string file in files)
                {
                    if (file.EndsWith(".ttf", StringComparison.OrdinalIgnoreCase) || 
                        file.EndsWith(".otf", StringComparison.OrdinalIgnoreCase))
                    {
                        LoadFontFile(file);
                    }
                }
            }
        }

        public static List<FontFamily> LoadFontFile(string filePath)
        {
            List<FontFamily> newFamilies = new List<FontFamily>();
            if (!File.Exists(filePath)) return newFamilies;

            try
            {
                string norm = Path.GetFullPath(filePath);
                if (loadedFiles.Contains(norm))
                {
                    foreach (var kvp in customFontFilePaths)
                    {
                        if (string.Equals(kvp.Value, norm, StringComparison.OrdinalIgnoreCase))
                        {
                            if (customFamilies.ContainsKey(kvp.Key))
                                newFamilies.Add(customFamilies[kvp.Key]);
                        }
                    }
                    return newFamilies;
                }

                // GDI+ FontFamily listesini alfabetik tutar; yeni eklenenleri önce/sonra farkından buluruz
                HashSet<string> beforeNames = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
                foreach (FontFamily ff in pfc.Families)
                {
                    beforeNames.Add(ff.Name);
                }

                pfc.AddFontFile(norm);
                loadedFiles.Add(norm);

                foreach (FontFamily ff in pfc.Families)
                {
                    if (!beforeNames.Contains(ff.Name))
                    {
                        customFamilies[ff.Name] = ff;
                        customFontFilePaths[ff.Name] = norm;
                        newFamilies.Add(ff);
                    }
                }

                // Eğer font mevcut bir ailenin ek stili ise (family sayısı artmadıysa) ilişkilendir
                if (newFamilies.Count == 0)
                {
                    foreach (FontFamily ff in pfc.Families)
                    {
                        if (!customFontFilePaths.ContainsKey(ff.Name))
                        {
                            customFamilies[ff.Name] = ff;
                            customFontFilePaths[ff.Name] = norm;
                            newFamilies.Add(ff);
                        }
                    }
                }
            }
            catch { }

            return newFamilies;
        }

        public static List<string> GetCustomFontNames()
        {
            EnsureInitialized();
            return new List<string>(customFamilies.Keys);
        }

        public static string GetFontFilePath(string fontName)
        {
            EnsureInitialized();
            string clean = CleanFontName(fontName);
            if (customFontFilePaths.ContainsKey(clean)) return customFontFilePaths[clean];
            return null;
        }

        public static string CleanFontName(string fontName)
        {
            if (string.IsNullOrEmpty(fontName)) return "Trebuchet MS";
            return fontName.Replace(" [Özel]", "").Replace("[Özel] ", "").Replace(" (Özel)", "").Trim();
        }

        public static FontFamily GetFontFamily(string fontName)
        {
            EnsureInitialized();
            string clean = CleanFontName(fontName);

            if (customFamilies.ContainsKey(clean))
            {
                return customFamilies[clean];
            }

            try
            {
                return new FontFamily(clean);
            }
            catch
            {
                try
                {
                    return new FontFamily("Trebuchet MS");
                }
                catch
                {
                    return FontFamily.GenericSansSerif;
                }
            }
        }

        public static Font CreateFont(string fontName, float size, FontStyle preferredStyle = FontStyle.Bold)
        {
            FontFamily ff = GetFontFamily(fontName);
            FontStyle style = ff.IsStyleAvailable(preferredStyle) ? preferredStyle : FontStyle.Regular;
            return new Font(ff, size, style);
        }

        public static Font CreateFont(string fontName, float size, FontStyle preferredStyle, GraphicsUnit unit)
        {
            FontFamily ff = GetFontFamily(fontName);
            FontStyle style = ff.IsStyleAvailable(preferredStyle) ? preferredStyle : FontStyle.Regular;
            return new Font(ff, size, style, unit);
        }
    }

    // ==========================================
    // 8. WINDOWS FORMS GUI INTERFACE

    public static string GetDefaultBakPath(string bakFileName)
    {
        EnsureEmbeddedTemplatesExtracted();

        string baseDir = AppDomain.CurrentDomain.BaseDirectory;
        string p = Path.Combine(baseDir, bakFileName);
        if (File.Exists(p)) return p;

        string emb = Path.Combine(GetTemplatesDir(), bakFileName);
        if (File.Exists(emb)) return emb;

        string gPath = Path.Combine(@"G:\Drive'ım\3D MODEL\Güvercin\OTO\İSİM MARKA KLİPS", bakFileName);
        if (File.Exists(gPath)) return gPath;

        string dPath = Path.Combine(@"D:\OTO-KLIPS", bakFileName);
        if (File.Exists(dPath)) return dPath;

        return emb;
    }
    // ==========================================
    // 8. WINDOWS FORMS GUI INTERFACE (MAINFORM)
    // ==========================================
    public class MainForm : Form
    {
        private GeneratorMode currentMode = GeneratorMode.IsimliKlips;

        // Mod Seçim Butonları
        private Button btnModeIsimli;
        private Button btnModeSirali;
        private Button btnModeMarka;
        private Label lblModeDesc;

        // İsimli & Marka Klips Kontrolleri
        private CardPanel grpTop;
        private CardPanel grpBot;
        private TextBox txtTopText;
        private CheckBox chkSoftG;
        private CheckBox chkAutoSpreadTop;
        private CheckBox chkAutoSpreadBot;
        private CheckBox chkAutoSpreadSeq;
        private TextBox txtBotText;
        private ComboBox cmbFontTop;
        private ComboBox cmbFontBot;
        private TextBox txtFontFilter;
        private NumericUpDown numTextHeightTop;
        private NumericUpDown numTextHeightBot;
        private NumericUpDown numStretchTop;
        private NumericUpDown numStretchBot;
        private NumericUpDown numCharGapTop;
        private NumericUpDown numCharGapBot;
        private NumericUpDown numWidthScaleTop;
        private NumericUpDown numWidthScaleBot;
        private Button btnSyncFonts;
        private Button btnLoadCustomFont;
        private Button btnOpenFontsFolder;
        private ModernButton btnColorTemp;
        private SwatchButton[] printerSlotChips = new SwatchButton[4];

        // Sıralı Klips Kontrolleri
        private CardPanel grpSeqNums;
        private CardPanel grpSeqFont;
        private Button btnPreset10;
        private Button btnPreset20;
        private Button btnPreset30;
        private Button btnPreset40;
        private Button btnPreset50;
        private NumericUpDown numSeqStart;
        private NumericUpDown numSeqEnd;
        private CheckBox chkIncludeGender;
        private TextBox txtSeqCustom;
        private Label lblSeqTotalCount;
        private ComboBox cmbSeqFont;
        private TextBox txtSeqFontFilter;
        private Button btnSeqLoadCustomFont;
        private NumericUpDown numSeqHeight;
        private NumericUpDown numSeqStretch;
        private NumericUpDown numSeqGap;
        private NumericUpDown numSeqWidth;

        // Ortak Geometri, Malzeme & Renk Kontrolleri
        private CardPanel grpParams;
        private ComboBox cmbLayerHeight;
        private NumericUpDown numEmboss;
        private NumericUpDown numEmbed;
        private NumericUpDown numChamfer;
        private ComboBox cmbMaterial;
        private ComboBox cmbModelHeight;
        private double lastSyncedModelHeightMm = 9.00;
        private ModernButton btnAdvancedGeo;
        private Label lblPreviewSummary;
        private string selectedBakPath = "";
        private Button btnBrowseBak;

        // Önizleme & İşlem Butonları
        private DoubleBufferedPanel pnlFontPreview;
        private CardPanel grpPreview;
        private Label lblScaleInfo;
        private Label lblColorCount;
        private Label lblDualColors;
        private ComboBox cmbColorPresets;
        private List<Color[]> colorPresetColors = new List<Color[]>();
        private bool isUpdatingColorPresets = false;
        private SwatchButton btnColorFlatBg;
        private SwatchButton btnColorFlatText;
        private SwatchButton btnColorDualBot;
        private SwatchButton btnColorDualTop;
        private SwatchButton btnColorDualText;
        private Button btnSwapColors;
        private Button btnSwapFlatColors;
        private Panel pnlFlatColorBox;
        private Panel pnlDualColorBox;
        private Color flatBgColor = Color.FromArgb(24, 24, 27);      // Düz Klips Zemin (Siyah)
        private Color flatTextColor = Color.FromArgb(255, 255, 255); // Düz Klips Yazı (Beyaz)
        private Color dualBotColor = Color.FromArgb(234, 179, 8);    // Çift Renk Alt Şerit (Sarı)
        private Color dualTopColor = Color.FromArgb(220, 38, 38);    // Çift Renk Üst Şerit (Kırmızı)
        private Color dualTextColor = Color.FromArgb(24, 24, 27);    // Çift Renk Yazı (Özel renk seçilirse)
        private bool isDualTextCross = true;

        private Button btnGenerate;
        private RadioButton rbSpeedFast;
        private RadioButton rbSpeedSlow;
        private Button btnOpenOrca;
        private Button btnOpenFolder;
        private Button btnLoad3mf;
        private Button btnViewInfo;
        private Button btnHistory;
        private Button btnContacts;
        private ToggleSwitch chkNoBrim;
        private TextBox txtLog;
        private string lastGeneratedPath = "";

        private List<string> allSystemFonts = new List<string>();
        private bool isUpdatingTopText = false;
        private bool isUpdatingBotText = false;

        private const double PreviewBedMm = 270.0;

        /// <summary>Tek klipsin 3D görünümü: yazılımla z-buffer çizim, sürükleyerek döndürme, tekerlekle yakınlaştırma.</summary>
        public class ClipViewer : Control
        {
            private PigeonRingGenerator.PreviewMesh mesh;
            private string status = "";
            public float DefaultYaw = (float)(30.0 * Math.PI / 180.0), DefaultPitch = 0.32f;
            private float yaw = (float)(30.0 * Math.PI / 180.0), pitch = 0.32f, zoom = 1.0f;
            private Point downAt;
            private int[] idBuf;
            private int idW, idH, idSS;
            public event Action<int> Picked;
            private float cx, cy, cz, radius = 10f;
            private Point last;
            private bool dragging;

            public ClipViewer()
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
                BackColor = Color.FromArgb(236, 240, 245);
                Cursor = Cursors.SizeAll;
            }

            public string Status { get { return status; } set { status = value ?? ""; Invalidate(); } }

            public void SetMesh(PigeonRingGenerator.PreviewMesh m, bool resetView)
            {
                if (resetView) { yaw = DefaultYaw; pitch = DefaultPitch; zoom = 1f; }
                Mesh = m;
            }

            public PigeonRingGenerator.PreviewMesh Mesh
            {
                get { return mesh; }
                set
                {
                    mesh = value;
                    if (mesh != null && mesh.Count > 0)
                    {
                        float x0 = float.MaxValue, y0 = float.MaxValue, z0 = float.MaxValue, x1 = float.MinValue, y1 = float.MinValue, z1 = float.MinValue;
                        float[] p = mesh.P;
                        for (int i = 0; i < p.Length; i += 3)
                        {
                            // tabla zemini (Obj = -1) sığdırmaya katılmaz: görünüm parçalara odaklanır
                            if (mesh.Obj != null && mesh.Obj[i / 9] < 0) continue;
                            if (p[i] < x0) x0 = p[i]; if (p[i] > x1) x1 = p[i];
                            if (p[i + 1] < y0) y0 = p[i + 1]; if (p[i + 1] > y1) y1 = p[i + 1];
                            if (p[i + 2] < z0) z0 = p[i + 2]; if (p[i + 2] > z1) z1 = p[i + 2];
                        }
                        if (x0 > x1) { x0 = y0 = z0 = 0; x1 = y1 = z1 = 10; }
                        cx = (x0 + x1) / 2; cy = (y0 + y1) / 2; cz = (z0 + z1) / 2;
                        radius = (float)Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0)) / 2;
                        if (mesh.Obj != null) radius = Math.Max(radius * 1.15f, 30f);   // tablada biraz pay, tek klipste de çevre görünsün
                    }
                    Rerender();
                }
            }

            protected override void OnMouseDown(MouseEventArgs e) { base.OnMouseDown(e); dragging = true; last = e.Location; downAt = e.Location; Focus(); }
            protected override void OnMouseUp(MouseEventArgs e)
            {
                base.OnMouseUp(e);
                bool wasDragging = dragging;
                dragging = false;
                if (Math.Abs(e.X - downAt.X) + Math.Abs(e.Y - downAt.Y) <= 3)
                {
                    if (Picked != null && idBuf != null && e.Button == MouseButtons.Left)
                    {
                        int px = e.X * idSS, py = e.Y * idSS;
                        if (px >= 0 && py >= 0 && px < idW && py < idH)
                        {
                            int id = idBuf[py * idW + px];
                            if (id >= 0) Picked(id);
                        }
                    }
                }
                else if (wasDragging) Rerender();   // bırakınca yumuşak kenarlı çizim
            }
            protected override void OnMouseMove(MouseEventArgs e)
            {
                base.OnMouseMove(e);
                if (!dragging) return;
                yaw += (e.X - last.X) * 0.012f;
                pitch = Math.Max(-1.4f, Math.Min(1.4f, pitch + (e.Y - last.Y) * 0.012f));
                last = e.Location;
                Rerender();
            }
            protected override void OnMouseWheel(MouseEventArgs e)
            {
                base.OnMouseWheel(e);
                zoom = Math.Max(0.6f, Math.Min(4f, zoom * (e.Delta > 0 ? 1.15f : 1 / 1.15f)));
                Rerender();
            }
            protected override void OnMouseDoubleClick(MouseEventArgs e)
            {
                base.OnMouseDoubleClick(e);
                yaw = DefaultYaw; pitch = DefaultPitch; zoom = 1f;
                Rerender();
            }
            protected override void OnResize(EventArgs e) { base.OnResize(e); Rerender(); }

            private void Rerender()
            {
                dirty = true;
                Invalidate();   // çizim OnPaint'te; ardışık fare hareketleri tek kareye birleşir
            }

            private bool dirty = true;
            private int[] rbuf, rids;
            private float[] rzb;
            private Bitmap frame;
            private int frameW, frameH;

            // Yazılımla z-buffer çizimi. Sürüklerken 1x (hızlı), bırakınca 2x (yumuşak kenar).
            private void RenderFrame()
            {
                int ss = dragging ? 1 : 2;
                int W = Math.Max(1, Width * ss), H = Math.Max(1, Height * ss);
                int N = W * H;
                if (rbuf == null || rbuf.Length != N) { rbuf = new int[N]; rzb = new float[N]; rids = new int[N]; }
                if (frame == null || frameW != W || frameH != H)
                {
                    if (frame != null) frame.Dispose();
                    frame = new Bitmap(W, H, System.Drawing.Imaging.PixelFormat.Format32bppArgb);
                    frameW = W; frameH = H;
                }
                int bg = BackColor.ToArgb();
                bool useIds = mesh.Obj != null;
                for (int i = 0; i < N; i++) { rbuf[i] = bg; rzb[i] = float.MaxValue; }
                if (useIds) for (int i = 0; i < N; i++) rids[i] = -1;

                float cyw = (float)Math.Cos(yaw), syw = (float)Math.Sin(yaw), cp = (float)Math.Cos(pitch), sp = (float)Math.Sin(pitch);
                float scale = Math.Min(W, H) * 0.46f / Math.Max(radius, 1e-3f) * zoom;
                float ox = W / 2f, oy = H / 2f;
                float[] p = mesh.P;
                int[] cols = mesh.C;
                int[] obj = mesh.Obj;
                int n = mesh.Count;
                float lx = -0.35f, ly = -0.75f, lz = 0.55f;
                float ll = (float)Math.Sqrt(lx * lx + ly * ly + lz * lz); lx /= ll; ly /= ll; lz /= ll;

                for (int t = 0; t < n; t++)
                {
                    int o = t * 9;
                    float x, y, z, y1;
                    x = p[o] - cx; y = p[o + 1] - cy; z = p[o + 2] - cz;
                    float ax0 = x * cyw - y * syw; y1 = x * syw + y * cyw;
                    float d0 = y1 * cp - z * sp, u0 = y1 * sp + z * cp;
                    x = p[o + 3] - cx; y = p[o + 4] - cy; z = p[o + 5] - cz;
                    float ax1 = x * cyw - y * syw; y1 = x * syw + y * cyw;
                    float d1 = y1 * cp - z * sp, u1 = y1 * sp + z * cp;
                    x = p[o + 6] - cx; y = p[o + 7] - cy; z = p[o + 8] - cz;
                    float ax2 = x * cyw - y * syw; y1 = x * syw + y * cyw;
                    float d2 = y1 * cp - z * sp, u2 = y1 * sp + z * cp;

                    float sx0 = ox + ax0 * scale, sy0 = oy - u0 * scale;
                    float sx1 = ox + ax1 * scale, sy1 = oy - u1 * scale;
                    float sx2 = ox + ax2 * scale, sy2 = oy - u2 * scale;

                    float minXf = Math.Min(sx0, Math.Min(sx1, sx2)), maxXf = Math.Max(sx0, Math.Max(sx1, sx2));
                    float minYf = Math.Min(sy0, Math.Min(sy1, sy2)), maxYf = Math.Max(sy0, Math.Max(sy1, sy2));
                    if (maxXf < 0 || maxYf < 0 || minXf >= W || minYf >= H) continue;
                    float area = (sx1 - sx0) * (sy2 - sy0) - (sx2 - sx0) * (sy1 - sy0);
                    if (area > -1e-6f && area < 1e-6f) continue;

                    // gölgelendirme
                    float ex = ax1 - ax0, ey = d1 - d0, ez = u1 - u0;
                    float fx = ax2 - ax0, fy = d2 - d0, fz = u2 - u0;
                    float nx = ey * fz - ez * fy, ny = ez * fx - ex * fz, nz = ex * fy - ey * fx;
                    float nl = (float)Math.Sqrt(nx * nx + ny * ny + nz * nz);
                    if (nl < 1e-12f) continue;
                    float dot = (nx * lx + ny * ly + nz * lz) / nl;
                    if (dot < 0) dot = -dot;
                    float shade = 0.38f + 0.62f * dot;
                    int c = cols[t];
                    int col = unchecked((int)0xFF000000) | ((int)(((c >> 16) & 255) * shade) << 16) | ((int)(((c >> 8) & 255) * shade) << 8) | (int)((c & 255) * shade);
                    int oid = useIds ? obj[t] : -1;

                    int minX = Math.Max(0, (int)minXf), maxX = Math.Min(W - 1, (int)maxXf);
                    int minY = Math.Max(0, (int)minYf), maxY = Math.Min(H - 1, (int)maxYf);
                    float inv = 1f / area;
                    // kenar fonksiyonları: x'te artımlı
                    float a0 = (sy1 - sy2) * inv, a1 = (sy2 - sy0) * inv;   // dw/dx
                    float px0 = minX + 0.5f;
                    for (int yy = minY; yy <= maxY; yy++)
                    {
                        float py = yy + 0.5f;
                        float w0 = ((sx1 - px0) * (sy2 - py) - (sx2 - px0) * (sy1 - py)) * inv;
                        float w1 = ((sx2 - px0) * (sy0 - py) - (sx0 - px0) * (sy2 - py)) * inv;
                        int idx = yy * W + minX;
                        for (int xx = minX; xx <= maxX; xx++, idx++, w0 += a0, w1 += a1)
                        {
                            float w2 = 1f - w0 - w1;
                            if (w0 < 0 || w1 < 0 || w2 < 0) continue;
                            float d = w0 * d0 + w1 * d1 + w2 * d2;
                            if (d < rzb[idx]) { rzb[idx] = d; rbuf[idx] = col; if (useIds) rids[idx] = oid; }
                        }
                    }
                }

                var bd = frame.LockBits(new Rectangle(0, 0, W, H), System.Drawing.Imaging.ImageLockMode.WriteOnly, System.Drawing.Imaging.PixelFormat.Format32bppArgb);
                System.Runtime.InteropServices.Marshal.Copy(rbuf, 0, bd.Scan0, N);
                frame.UnlockBits(bd);
                if (useIds) { idBuf = (int[])rids.Clone(); idW = W; idH = H; idSS = ss; }
                else idBuf = null;
            }

            protected override void OnPaint(PaintEventArgs e)
            {
                Graphics g = e.Graphics;
                bool has = mesh != null && mesh.Count > 0 && Width > 4 && Height > 4;
                if (has && dirty) { RenderFrame(); dirty = false; }
                g.Clear(BackColor);
                if (has && frame != null)
                {
                    if (frameW == Width && frameH == Height) g.DrawImageUnscaled(frame, 0, 0);
                    else
                    {
                        g.InterpolationMode = InterpolationMode.HighQualityBilinear;
                        g.PixelOffsetMode = PixelOffsetMode.HighQuality;
                        g.DrawImage(frame, new Rectangle(0, 0, Width, Height));
                    }
                }
                g.TextRenderingHint = TextRenderingHint.ClearTypeGridFit;
                using (Font f = new Font("Segoe UI", 8.5f))
                using (Brush b = new SolidBrush(Color.FromArgb(100, 116, 139)))
                {
                    if (status.Length > 0)
                    {
                        using (StringFormat sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center })
                            g.DrawString(status, f, b, new RectangleF(0, 0, Width, Height), sf);
                    }
                    else if (has)
                        g.DrawString("Sürükle: döndür · Tekerlek: yakınlaştır · Çift tık: sıfırla", f, b, 8, Height - 20);
                }
            }

            protected override void Dispose(bool disposing)
            {
                if (disposing && frame != null) { frame.Dispose(); frame = null; }
                base.Dispose(disposing);
            }
        }

        public class DoubleBufferedPanel : Panel
        {
            public DoubleBufferedPanel()
            {
                this.DoubleBuffered = true;
                this.SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true);
                this.UpdateStyles();
            }
        }

        public MainForm()
        {
            InitializeComponent();
            try
            {
                string icoPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "app.ico");
                if (File.Exists(icoPath))
                {
                    this.Icon = new Icon(icoPath);
                }
                else
                {
                    Icon exeIcon = Icon.ExtractAssociatedIcon(Application.ExecutablePath);
                    if (exeIcon != null) this.Icon = exeIcon;
                }
            }
            catch { }
        }



        // ==========================================
        // TASARIM SİSTEMİ (tek kaynak: renkler, yazı tipleri, ızgara)
        // ==========================================
        private static readonly Color UiBg = Color.FromArgb(243, 245, 249);        // pencere zemini
        private static readonly Color UiCard = Color.White;                        // kart zemini
        private static readonly Color UiBorder = Color.FromArgb(226, 230, 238);    // kart kenarı
        private static readonly Color UiField = Color.FromArgb(214, 219, 228);     // girdi kenarı
        private static readonly Color UiFieldHover = Color.FromArgb(180, 188, 202);
        private static readonly Color UiText = Color.FromArgb(15, 23, 42);         // ana metin
        private static readonly Color UiTextSoft = Color.FromArgb(51, 65, 85);
        private static readonly Color UiMuted = Color.FromArgb(100, 116, 139);     // etiket / ipucu
        private static readonly Color UiAccent = Color.FromArgb(37, 99, 235);      // ana eylem / odak
        private static readonly Color UiAccentHover = Color.FromArgb(29, 78, 216);
        private static readonly Color UiAccentSoft = Color.FromArgb(239, 246, 255);
        private static readonly Color UiTrack = Color.FromArgb(236, 239, 244);     // segment zemini
        private static readonly Color UiSuccess = Color.FromArgb(4, 120, 87);

        private const string UiFontName = "Segoe UI";
        private const string UiFontSemi = "Segoe UI Semibold";
        private const string UiIconFont = "Segoe MDL2 Assets";

        private const int UiMargin = 24;      // pencere kenar boşluğu
        private const int UiGap = 20;         // kartlar arası boşluk
        private const int UiPad = 24;         // kart iç boşluğu
        private const int UiCardW = 570;      // kart genişliği (iki sütun eşit)
        private const int UiCardH = 296;      // kart yüksekliği (tüm kartlar eşit)
        private const int UiColGap = 14;      // ızgara sütun boşluğu
        private const int UiColW = 120;       // 4 sütunlu ızgarada bir sütun ((570 - 2*24 - 3*14) / 4)
        private const int UiShellH = 34;      // girdi kutusu yüksekliği
        private static readonly int[] UiRow = { 56, 128, 200 };   // satır başları (etiket), kutu = +20

        private ToolTip uiTips;
        private DrawerPanel logDrawer;
        private DrawerPanel basketDrawer;
        private ModernButton btnShowLog;
        private ModernButton btnAddToBasket;
        private ModernButton btnOpenBasket;
        private ListBox lstBasket;
        private Label lblBasketSummary;
        private List<BasketItem> basketItems = new List<BasketItem>();
        private Timer logDrawerTimer;
        private bool logDrawerOpen;
        private bool basketDrawerOpen;
        private bool isApplyingAutoGap;
        private decimal? savedGapTop, savedGapBot, savedGapSeq;
        private decimal? lastAutoGapTop, lastAutoGapBot, lastAutoGapSeq;
        private int baseClientW;              // günlük kapalıyken pencere iç genişliği
        private const int LogDrawerW = 400;   // günlük açılınca pencereye eklenen genişlik
        private const int BasketDrawerW = 560; // sepet açılınca pencereye eklenen genişlik

        private static Font UiF(float size, bool semibold = false)
        {
            return new Font(semibold ? UiFontSemi : UiFontName, size, FontStyle.Regular);
        }

        private static bool UiHasIconFont()
        {
            try { using (FontFamily f = new FontFamily(UiIconFont)) return true; }
            catch { return false; }
        }
        private static readonly bool UiIconsAvailable = UiHasIconFont();

        private static GraphicsPath UiRound(RectangleF r, float radius)
        {
            GraphicsPath p = new GraphicsPath();
            float d = Math.Min(radius * 2f, Math.Min(r.Width, r.Height));
            if (d <= 0.5f) { p.AddRectangle(r); return p; }
            p.AddArc(r.X, r.Y, d, d, 180, 90);
            p.AddArc(r.Right - d, r.Y, d, d, 270, 90);
            p.AddArc(r.Right - d, r.Bottom - d, d, d, 0, 90);
            p.AddArc(r.X, r.Bottom - d, d, d, 90, 90);
            p.CloseFigure();
            return p;
        }

        private static void UiChevronDown(Graphics g, float cx, float cy, Color c, float w = 8f)
        {
            using (Pen p = new Pen(c, 1.6f) { StartCap = LineCap.Round, EndCap = LineCap.Round, LineJoin = LineJoin.Round })
                g.DrawLines(p, new[] { new PointF(cx - w / 2f, cy - w / 4f), new PointF(cx, cy + w / 4f), new PointF(cx + w / 2f, cy - w / 4f) });
        }

        private static void UiChevronUp(Graphics g, float cx, float cy, Color c, float w = 8f)
        {
            using (Pen p = new Pen(c, 1.6f) { StartCap = LineCap.Round, EndCap = LineCap.Round, LineJoin = LineJoin.Round })
                g.DrawLines(p, new[] { new PointF(cx - w / 2f, cy + w / 4f), new PointF(cx, cy - w / 4f), new PointF(cx + w / 2f, cy + w / 4f) });
        }

        // ------------------------------------------
        // KART: yuvarlak köşeli beyaz yüzey, başlığı kendisi çizer
        // ------------------------------------------
        public class CardPanel : Panel
        {
            public CardPanel()
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw | ControlStyles.UserPaint, true);
                BackColor = UiCard;
            }

            public override string Text
            {
                get { return base.Text; }
                set { base.Text = value; Invalidate(); }
            }

            protected override void OnPaintBackground(PaintEventArgs e)
            {
                Graphics g = e.Graphics;
                g.Clear(Parent != null ? Parent.BackColor : UiBg);
                g.SmoothingMode = SmoothingMode.AntiAlias;
                using (GraphicsPath p = UiRound(new RectangleF(0.5f, 0.5f, Width - 1.5f, Height - 1.5f), 12f))
                {
                    using (Brush b = new SolidBrush(UiCard)) g.FillPath(b, p);
                    using (Pen pen = new Pen(UiBorder)) g.DrawPath(pen, p);
                }
                using (Font f = UiF(11f, true))
                    TextRenderer.DrawText(g, Text, f, new Point(UiPad - 3, 17), UiText, TextFormatFlags.NoPrefix);
            }
        }

        // ------------------------------------------
        // GİRDİ KABI: TextBox / NumericUpDown / ComboBox için ortak yuvarlak kutu
        // (odakta mavi çerçeve, sayılarda birim + adım okları)
        // ------------------------------------------
        public class InputShell : Panel
        {
            private readonly Control inner;
            private readonly string unit;
            private readonly NumericUpDown num;
            private readonly Label unitLabel;
            private bool hover, focused;
            private int stepHover; // 0 yok, 1 yukarı, -1 aşağı
            private const int StepW = 22;

            public InputShell(Control innerControl, string unitText)
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw | ControlStyles.UserPaint, true);
                BackColor = UiCard;
                inner = innerControl;
                unit = unitText ?? "";
                num = innerControl as NumericUpDown;
                Cursor = Cursors.IBeam;

                Controls.Add(inner);
                if (num != null)
                {
                    unitLabel = new Label
                    {
                        Text = unit,
                        AutoSize = false,
                        BackColor = UiCard,
                        ForeColor = UiMuted,
                        Font = UiF(8.5f),
                        TextAlign = ContentAlignment.TopRight,
                        UseMnemonic = false
                    };
                    unitLabel.MouseDown += (s, e) => num.Focus();
                    Controls.Add(unitLabel);
                    unitLabel.BringToFront();
                }
                inner.GotFocus += (s, e) => { focused = true; Invalidate(); };
                inner.LostFocus += (s, e) => { focused = false; Invalidate(); };
                inner.MouseEnter += (s, e) => { hover = true; Invalidate(); };
                inner.MouseLeave += (s, e) => { hover = ClientRectangle.Contains(PointToClient(Cursor.Position)); Invalidate(); };
                inner.SizeChanged += (s, e) => LayoutInner();
                inner.FontChanged += (s, e) => LayoutInner();
                if (num != null)
                {
                    foreach (Control c in num.Controls) c.GotFocus += (s, e) => { focused = true; Invalidate(); };
                    foreach (Control c in num.Controls) c.LostFocus += (s, e) => { focused = false; Invalidate(); };
                }
                if (inner is ComboBox) Cursor = Cursors.Hand;
            }

            private int UnitW()
            {
                if (unit.Length == 0) return 0;
                using (Font f = UiF(8.5f)) return TextRenderer.MeasureText(unit, f).Width;
            }

            private int RightReserve()
            {
                if (inner is ComboBox) return 0;
                if (num != null) return StepW + 6 + Math.Max(UnitW(), 20);
                return 10 + (unit.Length > 0 ? UnitW() + 2 : 0);
            }

            public void LayoutInner()
            {
                if (inner is ComboBox)
                {
                    inner.SetBounds(2, Math.Max(1, (Height - inner.Height) / 2), Width - 4, inner.Height);
                    return;
                }
                int x = 11;
                int w = Math.Max(20, Width - x - RightReserve());
                if (num != null)
                {
                    // NumericUpDown, gizli ok düğmeleri için sağda ~18 px boş alan ayırır; o alanı birim etiketi örter
                    int coverW = Math.Max(UnitW(), 20);
                    inner.SetBounds(x, (Height - inner.Height) / 2, w + 18, inner.Height);
                    unitLabel.SetBounds(x + w, inner.Top + 2, coverW, inner.Height);
                    unitLabel.BringToFront();
                    return;
                }
                inner.SetBounds(x, (Height - inner.Height) / 2, w, inner.Height);
            }

            protected override void OnSizeChanged(EventArgs e) { base.OnSizeChanged(e); LayoutInner(); }
            protected override void OnMouseEnter(EventArgs e) { hover = true; Invalidate(); base.OnMouseEnter(e); }
            protected override void OnMouseLeave(EventArgs e) { hover = false; stepHover = 0; Invalidate(); base.OnMouseLeave(e); }

            private Rectangle StepRect { get { return new Rectangle(Width - StepW - 3, 3, StepW, Height - 6); } }

            protected override void OnMouseMove(MouseEventArgs e)
            {
                base.OnMouseMove(e);
                int sh = 0;
                if (num != null && StepRect.Contains(e.Location)) sh = e.Y < Height / 2 ? 1 : -1;
                Cursor = (num != null && sh != 0) ? Cursors.Hand : (inner is ComboBox ? Cursors.Hand : Cursors.IBeam);
                if (sh != stepHover) { stepHover = sh; Invalidate(); }
            }

            protected override void OnMouseDown(MouseEventArgs e)
            {
                base.OnMouseDown(e);
                if (num != null && StepRect.Contains(e.Location))
                {
                    if (e.Y < Height / 2) num.UpButton(); else num.DownButton();
                    num.Focus();
                    return;
                }
                inner.Focus();
                ComboBox cb = inner as ComboBox;
                if (cb != null) cb.DroppedDown = true;
            }

            protected override void OnPaintBackground(PaintEventArgs e)
            {
                Graphics g = e.Graphics;
                g.Clear(Parent != null ? Parent.BackColor : UiCard);
                g.SmoothingMode = SmoothingMode.AntiAlias;
                bool isFocused = focused || inner.ContainsFocus;
                Color border = isFocused ? UiAccent : (hover ? UiFieldHover : UiField);
                using (GraphicsPath p = UiRound(new RectangleF(0.5f, 0.5f, Width - 1.5f, Height - 1.5f), 8f))
                {
                    using (Brush b = new SolidBrush(Enabled ? UiCard : UiBg)) g.FillPath(b, p);
                    using (Pen pen = new Pen(border, isFocused ? 1.6f : 1f)) g.DrawPath(pen, p);
                }

                int right = Width - 10;
                if (num != null)
                {
                    Rectangle sr = StepRect;
                    if (stepHover != 0)
                    {
                        RectangleF hr = stepHover > 0
                            ? new RectangleF(sr.X, sr.Y, sr.Width, sr.Height / 2f)
                            : new RectangleF(sr.X, sr.Y + sr.Height / 2f, sr.Width, sr.Height / 2f);
                        using (GraphicsPath hp = UiRound(hr, 4f))
                        using (Brush hb = new SolidBrush(UiTrack)) g.FillPath(hb, hp);
                    }
                    float cx = sr.X + sr.Width / 2f;
                    UiChevronUp(g, cx, sr.Y + sr.Height * 0.28f, stepHover > 0 ? UiText : UiMuted, 7f);
                    UiChevronDown(g, cx, sr.Y + sr.Height * 0.72f, stepHover < 0 ? UiText : UiMuted, 7f);
                    right = sr.X - 2;
                }
                if (unit.Length > 0 && num == null)
                {
                    using (Font f = UiF(8.5f))
                    {
                        Size ts = TextRenderer.MeasureText(unit, f);
                        TextRenderer.DrawText(g, unit, f, new Point(right - ts.Width, (Height - ts.Height) / 2), UiMuted, TextFormatFlags.NoPrefix);
                    }
                }
            }
        }

        // ------------------------------------------
        // AÇILIR LİSTE: kapalı hali ve liste öğeleri tamamen özel çizim
        // ------------------------------------------
        public class ModernComboBox : ComboBox
        {
            [System.Runtime.InteropServices.StructLayout(System.Runtime.InteropServices.LayoutKind.Sequential)]
            private struct PAINTSTRUCT
            {
                public IntPtr hdc; public bool fErase; public int left, top, right, bottom;
                public bool fRestore; public bool fIncUpdate;
                [System.Runtime.InteropServices.MarshalAs(System.Runtime.InteropServices.UnmanagedType.ByValArray, SizeConst = 32)] public byte[] rgbReserved;
            }
            [System.Runtime.InteropServices.DllImport("user32.dll")] private static extern IntPtr BeginPaint(IntPtr hWnd, out PAINTSTRUCT ps);
            [System.Runtime.InteropServices.DllImport("user32.dll")] private static extern bool EndPaint(IntPtr hWnd, ref PAINTSTRUCT ps);

            public bool PreviewFonts;
            private bool hover;
            // Liste açıkken SelectedIndex fareyle gezilen satırı döndürür; tik işareti açılış anındaki seçime göre konur
            private int committedIndex = -1;
            private static readonly Dictionary<string, Font> fontCache = new Dictionary<string, Font>(StringComparer.OrdinalIgnoreCase);

            public ModernComboBox()
            {
                DropDownStyle = ComboBoxStyle.DropDownList;
                DrawMode = DrawMode.OwnerDrawVariable;
                FlatStyle = FlatStyle.Flat;
                Font = UiF(9.25f);
                ItemHeight = 20;
                DropDownHeight = 320;
                IntegralHeight = false;
                BackColor = UiCard;
                ForeColor = UiText;
            }

            protected override void OnMeasureItem(MeasureItemEventArgs e)
            {
                e.ItemHeight = PreviewFonts ? 30 : 28;
                base.OnMeasureItem(e);
            }

            private Font ItemFont(string name)
            {
                if (!PreviewFonts) return Font;
                Font f;
                if (fontCache.TryGetValue(name, out f)) return f;
                try { f = CreateSafeFont(name, 10.5f); } catch { f = null; }
                if (f == null) f = Font;
                fontCache[name] = f;
                return f;
            }

            protected override void OnDrawItem(DrawItemEventArgs e)
            {
                if (e.Index < 0) return;
                string text = GetItemText(Items[e.Index]);
                Graphics g = e.Graphics;
                if ((e.State & DrawItemState.ComboBoxEdit) == DrawItemState.ComboBoxEdit)
                {
                    using (Brush b = new SolidBrush(UiCard)) g.FillRectangle(b, e.Bounds);
                    DrawAutoFitText(g, text, Font, new Rectangle(e.Bounds.X + 7, e.Bounds.Y, Math.Max(10, e.Bounds.Width - 28), e.Bounds.Height), UiText);
                    return;
                }
                bool sel = (e.State & DrawItemState.Selected) == DrawItemState.Selected;
                using (Brush b = new SolidBrush(UiCard)) g.FillRectangle(b, e.Bounds);
                if (sel)
                {
                    g.SmoothingMode = SmoothingMode.AntiAlias;
                    RectangleF r = new RectangleF(e.Bounds.X + 3, e.Bounds.Y + 1, e.Bounds.Width - 6, e.Bounds.Height - 2);
                    using (GraphicsPath p = UiRound(r, 6f))
                    using (Brush hb = new SolidBrush(UiAccentSoft)) g.FillPath(hb, p);
                }
                bool current = e.Index == (DroppedDown ? committedIndex : SelectedIndex);
                TextRenderer.DrawText(g, text, ItemFont(text), new Rectangle(e.Bounds.X + 12, e.Bounds.Y, e.Bounds.Width - 36, e.Bounds.Height),
                    sel ? UiAccent : UiText, TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix);
                if (current)
                {
                    using (Pen p = new Pen(UiAccent, 1.8f) { StartCap = LineCap.Round, EndCap = LineCap.Round })
                    {
                        g.SmoothingMode = SmoothingMode.AntiAlias;
                        float cx = e.Bounds.Right - 18, cy = e.Bounds.Y + e.Bounds.Height / 2f;
                        g.DrawLines(p, new[] { new PointF(cx - 4, cy), new PointF(cx - 1, cy + 3), new PointF(cx + 4, cy - 3) });
                    }
                }
            }

            private static void DrawAutoFitText(Graphics g, string text, Font baseFont, Rectangle rect, Color color)
            {
                if (string.IsNullOrEmpty(text)) return;
                TextFormatFlags mFlags = TextFormatFlags.NoPrefix | TextFormatFlags.SingleLine | TextFormatFlags.NoPadding;
                float sz = baseFont.Size;
                Font fitFont = baseFont;
                bool disposeFit = false;
                while (sz > 6.5f && TextRenderer.MeasureText(g, text, fitFont, Size.Empty, mFlags).Width > rect.Width)
                {
                    if (disposeFit) fitFont.Dispose();
                    sz -= 0.5f;
                    fitFont = new Font(baseFont.FontFamily, sz, baseFont.Style);
                    disposeFit = true;
                }
                TextRenderer.DrawText(g, text, fitFont, rect, color,
                    TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix | TextFormatFlags.SingleLine);
                if (disposeFit) fitFont.Dispose();
            }

            private void PaintClosed(Graphics g)
            {
                g.Clear(UiCard);
                g.SmoothingMode = SmoothingMode.AntiAlias;
                string text = SelectedIndex >= 0 ? GetItemText(SelectedItem) : Text;
                DrawAutoFitText(g, text, Font, new Rectangle(7, 0, Math.Max(10, Width - 28), Height), Enabled ? UiText : UiMuted);
                if (DroppedDown) UiChevronUp(g, Width - 15, Height / 2f, UiAccent);
                else UiChevronDown(g, Width - 15, Height / 2f + 0.5f, hover ? UiText : UiMuted);
            }

            protected override void WndProc(ref Message m)
            {
                const int WM_PAINT = 0x000F;
                if (m.Msg == WM_PAINT)
                {
                    PAINTSTRUCT ps;
                    IntPtr hdc = BeginPaint(m.HWnd, out ps);
                    try
                    {
                        using (Graphics g = Graphics.FromHdc(hdc)) PaintClosed(g);
                    }
                    finally { EndPaint(m.HWnd, ref ps); }
                    return;
                }
                base.WndProc(ref m);
            }

            protected override void OnMouseEnter(EventArgs e) { hover = true; Invalidate(); base.OnMouseEnter(e); }
            protected override void OnMouseLeave(EventArgs e) { hover = false; Invalidate(); base.OnMouseLeave(e); }
            protected override void OnSelectedIndexChanged(EventArgs e) { Invalidate(); base.OnSelectedIndexChanged(e); }
            protected override void OnDropDown(EventArgs e)
            {
                committedIndex = SelectedIndex;
                try
                {
                    int maxW = Width;
                    using (Graphics g = CreateGraphics())
                    {
                        for (int i = 0; i < Items.Count; i++)
                        {
                            string t = GetItemText(Items[i]);
                            int w = TextRenderer.MeasureText(g, t, ItemFont(t), Size.Empty, TextFormatFlags.NoPrefix).Width + 44;
                            if (w > maxW) maxW = w;
                        }
                    }
                    if (DropDownWidth < maxW) DropDownWidth = Math.Min(420, maxW);
                }
                catch { }
                Invalidate();
                base.OnDropDown(e);
            }
            protected override void OnDropDownClosed(EventArgs e) { Invalidate(); if (Parent != null) Parent.Invalidate(); base.OnDropDownClosed(e); }
            protected override void OnGotFocus(EventArgs e) { Invalidate(); base.OnGotFocus(e); }
            protected override void OnLostFocus(EventArgs e) { Invalidate(); base.OnLostFocus(e); }
        }

        // ------------------------------------------
        // DÜĞME: ana / ikincil / sade / segment türleri, yuvarlak köşe, simge desteği
        // ------------------------------------------
        public enum ButtonKind { Primary, Secondary, Ghost, Segment }

        public class ModernButton : Button
        {
            public ButtonKind Kind = ButtonKind.Secondary;
            public string Icon = "";
            public bool IsFourColorBadge = false;
            private bool active;
            private bool hover, pressed;

            public bool Active { get { return active; } set { active = value; Invalidate(); } }

            public ModernButton()
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
                FlatStyle = FlatStyle.Flat;
                FlatAppearance.BorderSize = 0;
                Cursor = Cursors.Hand;
                UseMnemonic = false;
                Font = UiF(9f);
            }

            protected override bool ShowFocusCues { get { return false; } }
            protected override void OnMouseEnter(EventArgs e) { hover = true; Invalidate(); base.OnMouseEnter(e); }
            protected override void OnMouseLeave(EventArgs e) { hover = false; pressed = false; Invalidate(); base.OnMouseLeave(e); }
            protected override void OnMouseDown(MouseEventArgs e) { pressed = true; Invalidate(); base.OnMouseDown(e); }
            protected override void OnMouseUp(MouseEventArgs e) { pressed = false; Invalidate(); base.OnMouseUp(e); }
            protected override void OnEnabledChanged(EventArgs e) { Invalidate(); base.OnEnabledChanged(e); }
            protected override void OnTextChanged(EventArgs e) { Invalidate(); base.OnTextChanged(e); }

            protected override void OnPaint(PaintEventArgs e)
            {
                Graphics g = e.Graphics;
                g.Clear(Parent != null ? Parent.BackColor : UiCard);
                g.SmoothingMode = SmoothingMode.AntiAlias;

                Color fill = Color.Empty, border = Color.Empty, fg = UiTextSoft;
                float radius = 8f;
                Font font = Font;
                bool disposeFont = false;
                switch (Kind)
                {
                    case ButtonKind.Primary:
                        fill = !Enabled ? Color.FromArgb(147, 177, 238) : (pressed ? Color.FromArgb(30, 64, 175) : (hover ? UiAccentHover : UiAccent));
                        fg = Color.White; radius = 10f;
                        font = UiF(Font.Size, true); disposeFont = true;
                        break;
                    case ButtonKind.Secondary:
                        if (active)
                        {
                            fill = pressed ? Color.FromArgb(30, 64, 175) : (hover ? UiAccentHover : UiAccent);
                            border = fill;
                            fg = Color.White;
                            font = UiF(Font.Size, true); disposeFont = true;
                        }
                        else
                        {
                            fill = pressed ? UiTrack : (hover ? Color.FromArgb(248, 250, 252) : UiCard);
                            border = hover ? UiFieldHover : UiField;
                            fg = Enabled ? UiTextSoft : UiMuted;
                        }
                        break;
                    case ButtonKind.Ghost:
                        fill = pressed ? Color.FromArgb(226, 232, 240) : (hover ? UiTrack : Color.Empty);
                        fg = Enabled ? UiTextSoft : UiMuted;
                        break;
                    case ButtonKind.Segment:
                        if (active) { fill = UiCard; fg = UiText; font = UiF(Font.Size, true); disposeFont = true; }
                        else { fill = hover ? Color.FromArgb(226, 231, 239) : Color.Empty; fg = hover ? UiText : UiMuted; }
                        radius = 7f;
                        break;
                }

                RectangleF r = new RectangleF(0.5f, 0.5f, Width - 1.5f, Height - 1.5f);
                if (IsFourColorBadge)
                {
                    Color bFill = pressed ? Color.FromArgb(224, 231, 255) : (hover ? Color.FromArgb(238, 242, 255) : Color.FromArgb(248, 250, 252));
                    Color bBorder = hover ? Color.FromArgb(79, 70, 229) : Color.FromArgb(99, 102, 241);
                    Color bFg = Color.FromArgb(30, 41, 59);
                    using (GraphicsPath bp = UiRound(new RectangleF(1f, 1f, Width - 2.5f, Height - 2.5f), 8f))
                    {
                        using (Brush b = new SolidBrush(bFill)) g.FillPath(b, bp);
                        using (Pen pen = new Pen(bBorder, 1.8f)) g.DrawPath(pen, bp);
                    }
                    Color[] dots = new Color[]
                    {
                        Color.FromArgb(250, 204, 21),
                        Color.FromArgb(220, 38, 38),
                        Color.FromArgb(37, 99, 235),
                        Color.FromArgb(22, 163, 74)
                    };
                    int dotSz = 7, dotGap = 2;
                    int dotStartX = 8;
                    int dotY = (Height - dotSz) / 2;
                    for (int di = 0; di < dots.Length; di++)
                    {
                        int dx = dotStartX + di * (dotSz + dotGap);
                        using (Brush db = new SolidBrush(dots[di])) g.FillEllipse(db, dx, dotY, dotSz, dotSz);
                        using (Pen dp = new Pen(Color.FromArgb(60, 15, 23, 42), 0.8f)) g.DrawEllipse(dp, dx, dotY, dotSz, dotSz);
                    }
                    int dotsEnd = dotStartX + dots.Length * dotSz + (dots.Length - 1) * dotGap + 4;
                    using (Font bf = UiF(Font.Size, true))
                    {
                        TextFormatFlags bFlags = TextFormatFlags.NoPrefix | TextFormatFlags.SingleLine | TextFormatFlags.NoPadding;
                        Size bts = TextRenderer.MeasureText(g, Text, bf, Size.Empty, bFlags);
                        int bx = dotsEnd + Math.Max(0, (Width - dotsEnd - bts.Width - 6) / 2);
                        TextRenderer.DrawText(g, Text, bf, new Point(bx, (Height - bts.Height) / 2), bFg, bFlags);
                    }
                    return;
                }
                if (Kind == ButtonKind.Segment && active)
                {
                    using (GraphicsPath sp = UiRound(new RectangleF(r.X, r.Y + 1f, r.Width, r.Height), radius))
                    using (Brush sb = new SolidBrush(Color.FromArgb(28, 15, 23, 42))) g.FillPath(sb, sp);
                    r = new RectangleF(r.X, r.Y, r.Width, r.Height - 1f);
                }
                using (GraphicsPath p = UiRound(r, radius))
                {
                    if (fill != Color.Empty) using (Brush b = new SolidBrush(fill)) g.FillPath(b, p);
                    if (border != Color.Empty) using (Pen pen = new Pen(border)) g.DrawPath(pen, p);
                }

                bool hasIcon = UiIconsAvailable && !string.IsNullOrEmpty(Icon);
                using (Font iconFont = hasIcon ? new Font(UiIconFont, Kind == ButtonKind.Primary ? 11f : 9.5f) : null)
                {
                    TextFormatFlags flags = TextFormatFlags.NoPrefix | TextFormatFlags.SingleLine | TextFormatFlags.NoPadding;
                    Size ts = TextRenderer.MeasureText(g, Text, font, Size.Empty, flags);
                    Size isz = hasIcon ? TextRenderer.MeasureText(g, Icon, iconFont, Size.Empty, flags) : Size.Empty;
                    int gap = (hasIcon && Text.Length > 0) ? 7 : 0;
                    int total = isz.Width + gap + ts.Width;
                    int x = (Width - total) / 2;
                    if (hasIcon)
                    {
                        TextRenderer.DrawText(g, Icon, iconFont, new Point(x, (Height - isz.Height) / 2 + 1), fg, flags);
                        x += isz.Width + gap;
                    }
                    TextRenderer.DrawText(g, Text, font, new Point(x, (Height - ts.Height) / 2), fg, flags);
                }
                if (disposeFont) font.Dispose();
            }
        }

        // ------------------------------------------
        // RENK ÇİPİ: daire, rengi BackColor'dan okur
        // ------------------------------------------
        public class SwatchButton : Button
        {
            private bool hover;
            public string Caption = "";
            public SwatchButton()
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint, true);
                FlatStyle = FlatStyle.Flat;
                FlatAppearance.BorderSize = 0;
                Cursor = Cursors.Hand;
            }
            protected override bool ShowFocusCues { get { return false; } }
            protected override void OnMouseEnter(EventArgs e) { hover = true; Invalidate(); base.OnMouseEnter(e); }
            protected override void OnMouseLeave(EventArgs e) { hover = false; Invalidate(); base.OnMouseLeave(e); }
            protected override void OnBackColorChanged(EventArgs e) { Invalidate(); base.OnBackColorChanged(e); }
            protected override void OnPaint(PaintEventArgs e)
            {
                Graphics g = e.Graphics;
                g.Clear(Parent != null ? Parent.BackColor : UiCard);
                g.SmoothingMode = SmoothingMode.AntiAlias;
                float d = Math.Min(Width, Height) - 2f;
                RectangleF outer = new RectangleF((Width - d) / 2f, (Height - d) / 2f, d, d);
                using (Pen ring = new Pen(hover ? UiAccent : UiField, hover ? 2f : 1f)) g.DrawEllipse(ring, outer);
                RectangleF inner = RectangleF.Inflate(outer, -3.5f, -3.5f);
                using (Brush b = new SolidBrush(BackColor)) g.FillEllipse(b, inner);
                using (Pen p = new Pen(Color.FromArgb(40, 0, 0, 0))) g.DrawEllipse(p, inner);
                if (Caption.Length > 0)
                {
                    bool light = (BackColor.R * 0.299 + BackColor.G * 0.587 + BackColor.B * 0.114) > 150;
                    g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.AntiAliasGridFit;
                    using (Font f = UiF(7.5f, true))
                    using (Brush tb = new SolidBrush(light ? UiText : Color.White))
                    using (StringFormat sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center, FormatFlags = StringFormatFlags.NoClip })
                    {
                        g.DrawString(Caption, f, tb, new RectangleF(inner.X + 0.4f, inner.Y + 0.6f, inner.Width, inner.Height), sf);
                    }
                }
            }
        }

        // ------------------------------------------
        // AÇMA/KAPAMA ANAHTARI (CheckBox tabanlı)
        // ------------------------------------------
        public class ToggleSwitch : CheckBox
        {
            private bool hover;
            public ToggleSwitch()
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
                Cursor = Cursors.Hand;
                AutoSize = false;
                Font = UiF(9f);
                UseMnemonic = false;
            }
            protected override bool ShowFocusCues { get { return false; } }
            public int PreferredW
            {
                get { using (Graphics g = CreateGraphics()) return 44 + TextRenderer.MeasureText(g, Text, Font).Width; }
            }
            protected override void OnMouseEnter(EventArgs e) { hover = true; Invalidate(); base.OnMouseEnter(e); }
            protected override void OnMouseLeave(EventArgs e) { hover = false; Invalidate(); base.OnMouseLeave(e); }
            protected override void OnCheckedChanged(EventArgs e) { Invalidate(); base.OnCheckedChanged(e); }
            protected override void OnPaint(PaintEventArgs e)
            {
                Graphics g = e.Graphics;
                g.Clear(Parent != null ? Parent.BackColor : UiCard);
                g.SmoothingMode = SmoothingMode.AntiAlias;
                RectangleF track = new RectangleF(1, (Height - 20) / 2f, 36, 20);
                using (GraphicsPath p = UiRound(track, 10f))
                using (Brush b = new SolidBrush(Checked ? (hover ? UiAccentHover : UiAccent) : (hover ? Color.FromArgb(186, 194, 208) : Color.FromArgb(203, 210, 222))))
                    g.FillPath(b, p);
                float kx = Checked ? track.Right - 18f : track.X + 2f;
                using (Brush sh = new SolidBrush(Color.FromArgb(40, 0, 0, 0))) g.FillEllipse(sh, kx, track.Y + 2.6f, 16, 16);
                g.FillEllipse(Brushes.White, kx, track.Y + 2f, 16, 16);
                TextRenderer.DrawText(g, Text, Font, new Rectangle(44, 0, Width - 44, Height), UiTextSoft,
                    TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);
            }
        }

        // ------------------------------------------
        // SEGMENT: gri zemin üzerinde hap şeklinde seçenekler
        // ------------------------------------------
        public class SegmentTrack : Panel
        {
            public SegmentTrack()
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
                BackColor = UiTrack;
            }
            protected override void OnPaintBackground(PaintEventArgs e)
            {
                Graphics g = e.Graphics;
                g.Clear(Parent != null ? Parent.BackColor : UiCard);
                g.SmoothingMode = SmoothingMode.AntiAlias;
                using (GraphicsPath p = UiRound(new RectangleF(0, 0, Width - 0.5f, Height - 0.5f), 9f))
                using (Brush b = new SolidBrush(UiTrack)) g.FillPath(b, p);
            }
        }

        public class SegmentRadio : RadioButton
        {
            private bool hover;
            public SegmentRadio()
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
                Cursor = Cursors.Hand;
                AutoSize = false;
                Font = UiF(9f);
                UseMnemonic = false;
            }
            protected override bool ShowFocusCues { get { return false; } }
            protected override void OnMouseEnter(EventArgs e) { hover = true; Invalidate(); base.OnMouseEnter(e); }
            protected override void OnMouseLeave(EventArgs e) { hover = false; Invalidate(); base.OnMouseLeave(e); }
            protected override void OnCheckedChanged(EventArgs e) { Invalidate(); base.OnCheckedChanged(e); }
            protected override void OnPaint(PaintEventArgs e)
            {
                Graphics g = e.Graphics;
                g.Clear(Parent != null ? Parent.BackColor : UiTrack);
                g.SmoothingMode = SmoothingMode.AntiAlias;
                if (Checked)
                {
                    using (GraphicsPath sp = UiRound(new RectangleF(0.5f, 1.5f, Width - 1.5f, Height - 2f), 7f))
                    using (Brush sb = new SolidBrush(Color.FromArgb(28, 15, 23, 42))) g.FillPath(sb, sp);
                    using (GraphicsPath p = UiRound(new RectangleF(0.5f, 0.5f, Width - 1.5f, Height - 2f), 7f))
                        g.FillPath(Brushes.White, p);
                }
                using (Font f = Checked ? UiF(Font.Size, true) : UiF(Font.Size))
                    TextRenderer.DrawText(g, Text, f, new Rectangle(0, 0, Width, Height - 1), Checked ? UiText : (hover ? UiText : UiMuted),
                        TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix);
            }
        }

        // ------------------------------------------
        // HAP ETİKET: vurgulu bilgi (ör. toplam klips sayısı)
        // ------------------------------------------
        public class PillLabel : Label
        {
            public PillLabel()
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint, true);
                UseMnemonic = false;
            }
            protected override void OnPaint(PaintEventArgs e)
            {
                Graphics g = e.Graphics;
                g.Clear(Parent != null ? Parent.BackColor : UiCard);
                g.SmoothingMode = SmoothingMode.AntiAlias;
                using (GraphicsPath p = UiRound(new RectangleF(0.5f, 0.5f, Width - 1.5f, Height - 1.5f), 8f))
                using (Brush b = new SolidBrush(UiAccentSoft)) g.FillPath(b, p);
                TextRenderer.DrawText(g, Text, Font, new Rectangle(12, 0, Width - 24, Height), UiAccent,
                    TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);
            }
        }

        // ------------------------------------------
        // ÜST / ALT BAR: düz beyaz şerit, ince ayırıcı çizgi
        // ------------------------------------------
        public class DrawerPanel : Panel
        {
            public DrawerPanel()
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
                BackColor = UiCard;
            }
            protected override void OnPaintBackground(PaintEventArgs e)
            {
                e.Graphics.Clear(UiCard);
                using (Pen p = new Pen(UiBorder)) e.Graphics.DrawLine(p, 0, 0, 0, Height);
            }
        }

        public class BarPanel : Panel
        {
            public bool LineAtBottom = true;
            public BarPanel()
            {
                SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
                BackColor = UiCard;
            }
            protected override void OnPaintBackground(PaintEventArgs e)
            {
                e.Graphics.Clear(UiCard);
                using (Pen p = new Pen(UiBorder))
                {
                    int y = LineAtBottom ? Height - 1 : 0;
                    e.Graphics.DrawLine(p, 0, y, Width, y);
                }
            }
        }

        // ==========================================
        // YERLEŞİM YARDIMCILARI
        // ==========================================
        private static int UiCol(int i) { return UiPad + i * (UiColW + UiColGap); }
        private static int UiSpan(int cols) { return cols * UiColW + (cols - 1) * UiColGap; }
        private static int UiShellY(int row) { return UiRow[row] + 20; }

        private CardPanel UiMakeCard(string title, int x, int y)
        {
            CardPanel c = new CardPanel { Text = title, Location = new Point(x, y), Size = new Size(UiCardW, UiCardH) };
            this.Controls.Add(c);
            return c;
        }

        private Label UiLabel(Control parent, string text, int x, int y, int w)
        {
            Label l = new Label
            {
                Text = text,
                Location = new Point(x, y),
                Size = new Size(w, 17),
                Font = UiF(8.5f),
                ForeColor = UiMuted,
                UseMnemonic = false,
                AutoEllipsis = true
            };
            parent.Controls.Add(l);
            return l;
        }

        private InputShell UiShell(Control parent, Control inner, string unit, int x, int y, int w, int h = UiShellH)
        {
            InputShell s = new InputShell(inner, unit) { Location = new Point(x, y), Size = new Size(w, h) };
            parent.Controls.Add(s);
            s.LayoutInner();
            return s;
        }

        private NumericUpDown UiNumber(Control parent, string label, string unit, int col, int row, decimal min, decimal max, decimal value, int decimals, decimal step)
        {
            UiLabel(parent, label, UiCol(col), UiRow[row], UiColW);
            NumericUpDown n = new NumericUpDown
            {
                Minimum = min,
                Maximum = max,
                Value = value,
                DecimalPlaces = decimals,
                Increment = step,
                BorderStyle = BorderStyle.None,
                Font = UiF(9.5f),
                ForeColor = UiText,
                BackColor = UiCard
            };
            if (n.Controls.Count > 0) n.Controls[0].Visible = false;   // yerel ok düğmeleri gizli, kab kendi oklarını çizer
            UiShell(parent, n, unit, UiCol(col), UiShellY(row), UiColW);
            return n;
        }

        private ModernComboBox UiCombo(Control parent, int x, int y, int w, bool previewFonts = false)
        {
            ModernComboBox c = new ModernComboBox { PreviewFonts = previewFonts, Width = w - 4 };
            if (previewFonts) c.DropDownWidth = Math.Max(w, 260);
            UiShell(parent, c, "", x, y, w);
            return c;
        }

        private TextBox UiTextBox(Control parent, int x, int y, int w, int h = UiShellH, float fontSize = 9.5f)
        {
            TextBox t = new TextBox { BorderStyle = BorderStyle.None, Font = UiF(fontSize), ForeColor = UiText, BackColor = UiCard };
            UiShell(parent, t, "", x, y, w, h);
            return t;
        }

        private ModernButton UiButton(Control parent, string text, string icon, ButtonKind kind, int x, int y, int w, int h)
        {
            ModernButton b = new ModernButton { Text = text, Icon = icon, Kind = kind, Location = new Point(x, y), Size = new Size(w, h) };
            parent.Controls.Add(b);
            return b;
        }

        private SwatchButton UiSwatch(Control parent, int x, int y, Color c, string caption, EventHandler onClick, string tip)
        {
            SwatchButton b = new SwatchButton { Location = new Point(x, y), Size = new Size(UiShellH, UiShellH), BackColor = c, Caption = caption };
            b.Click += onClick;
            uiTips.SetToolTip(b, tip);
            parent.Controls.Add(b);
            return b;
        }

        private void ShowLogWindow() { SetLogDrawer(true); }

        private void SetLogDrawer(bool open)
        {
            if (logDrawer == null) return;
            if (open && basketDrawerOpen) { basketDrawerOpen = false; if (basketDrawer != null) { basketDrawer.Visible = false; basketDrawer.Left = baseClientW; } }
            if (logDrawerOpen == open) return;
            logDrawerOpen = open;
            if (open)
            {
                logDrawer.Left = baseClientW;
                logDrawer.Visible = true;
                logDrawer.BringToFront();
            }
            logDrawerTimer.Start();
        }

        private void SetBasketDrawer(bool open)
        {
            if (basketDrawer == null) return;
            if (open && logDrawerOpen) { logDrawerOpen = false; if (logDrawer != null) { logDrawer.Visible = false; logDrawer.Left = baseClientW; } }
            if (basketDrawerOpen == open) return;
            basketDrawerOpen = open;
            if (open)
            {
                basketDrawer.Left = baseClientW;
                basketDrawer.Visible = true;
                basketDrawer.BringToFront();
            }
            logDrawerTimer.Start();
        }

        private void LogDrawerTimer_Tick(object sender, EventArgs e)
        {
            DrawerPanel activeDrawer = basketDrawerOpen ? basketDrawer : (logDrawerOpen ? logDrawer : null);
            if (activeDrawer != null)
            {
                int targetLeft = baseClientW - activeDrawer.Width;
                int cur = activeDrawer.Left;
                if (cur == targetLeft)
                {
                    logDrawerTimer.Stop();
                    if (logDrawerOpen) { txtLog.SelectionStart = txtLog.TextLength; txtLog.ScrollToCaret(); }
                    return;
                }
                int step = Math.Max(18, Math.Abs(cur - targetLeft) / 3);
                int next = cur > targetLeft ? Math.Max(targetLeft, cur - step) : Math.Min(targetLeft, cur + step);
                activeDrawer.Left = next;
                if (next == targetLeft)
                {
                    logDrawerTimer.Stop();
                    if (logDrawerOpen) { txtLog.SelectionStart = txtLog.TextLength; txtLog.ScrollToCaret(); }
                }
                return;
            }
            bool anyMoving = false;
            if (logDrawer != null && logDrawer.Visible)
            {
                int next = Math.Min(baseClientW, logDrawer.Left + Math.Max(20, (baseClientW - logDrawer.Left) / 2));
                logDrawer.Left = next;
                if (next >= baseClientW) logDrawer.Visible = false; else anyMoving = true;
            }
            if (basketDrawer != null && basketDrawer.Visible)
            {
                int next = Math.Min(baseClientW, basketDrawer.Left + Math.Max(20, (baseClientW - basketDrawer.Left) / 2));
                basketDrawer.Left = next;
                if (next >= baseClientW) basketDrawer.Visible = false; else anyMoving = true;
            }
            if (!anyMoving) logDrawerTimer.Stop();
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            // Kartların altına yumuşak gölge
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            foreach (Control c in this.Controls)
            {
                if (!(c is CardPanel) || !c.Visible) continue;
                for (int i = 3; i >= 1; i--)
                {
                    RectangleF r = new RectangleF(c.Left - i + 1, c.Top - i + 3, c.Width + 2 * i - 2, c.Height + 2 * i - 2);
                    using (GraphicsPath p = UiRound(r, 12f + i))
                    using (Brush b = new SolidBrush(Color.FromArgb(7, 15, 23, 42))) g.FillPath(b, p);
                }
            }
        }

        private void InitializeComponent()
        {
            const int headerH = 68;
            const int footerH = 76;
            int clientW = UiMargin + UiCardW + UiGap + UiCardW + UiMargin;   // 1040
            int yA = headerH + UiMargin;
            int yB = yA + UiCardH + UiGap;
            int clientH = yB + UiCardH + UiMargin + footerH;                 // 696
            int xL = UiMargin;
            int xR = UiMargin + UiCardW + UiGap;
            int inW = UiCardW - 2 * UiPad;                                   // kart iç genişliği (452)

            this.Text = "Güvercin Halkası 3MF Üretici";
            this.ClientSize = new Size(clientW, clientH);
            this.FormBorderStyle = FormBorderStyle.FixedSingle;
            this.MaximizeBox = false;
            this.StartPosition = FormStartPosition.CenterScreen;
            this.Font = UiF(9f);
            this.BackColor = UiBg;
            this.ForeColor = UiText;
            this.DoubleBuffered = true;

            uiTips = new ToolTip { AutoPopDelay = 20000, InitialDelay = 850, ReshowDelay = 300 };

            // ==========================================
            // ÜST BAR: logo, başlık, mod açıklaması, mod seçici
            // ==========================================
            BarPanel pnlHeader = new BarPanel { Dock = DockStyle.Top, Height = headerH, LineAtBottom = true };
            this.Controls.Add(pnlHeader);

            Panel logo = new Panel { Location = new Point(UiMargin, 16), Size = new Size(36, 36), BackColor = UiCard };
            logo.Paint += (s, e) =>
            {
                Graphics g = e.Graphics;
                g.SmoothingMode = SmoothingMode.AntiAlias;
                g.Clear(UiCard);
                using (GraphicsPath p = UiRound(new RectangleF(0, 0, 35.5f, 35.5f), 10f))
                using (Brush b = new LinearGradientBrush(new Rectangle(0, 0, 36, 36), Color.FromArgb(59, 130, 246), Color.FromArgb(29, 78, 216), 45f))
                    g.FillPath(b, p);
                using (Pen ring = new Pen(Color.White, 3f)) g.DrawEllipse(ring, 9.5f, 9.5f, 17f, 17f);
                using (Pen band = new Pen(Color.FromArgb(150, 255, 255, 255), 1.5f)) g.DrawLine(band, 9.5f, 18f, 26.5f, 18f);
            };
            pnlHeader.Controls.Add(logo);

            Label lblTitle = new Label
            {
                Text = "Güvercin Halkası Üretici",
                Location = new Point(UiMargin + 48, 13),
                AutoSize = true,
                Font = UiF(12.5f, true),
                ForeColor = UiText,
                BackColor = UiCard,
                UseMnemonic = false
            };
            pnlHeader.Controls.Add(lblTitle);

            lblModeDesc = new Label
            {
                Location = new Point(UiMargin + 50, 38),
                Size = new Size(340, 18),
                Font = UiF(8.75f),
                ForeColor = UiMuted,
                BackColor = UiCard,
                UseMnemonic = false,
                AutoEllipsis = true
            };
            pnlHeader.Controls.Add(lblModeDesc);

            Label lblPrinterSlots = new Label
            {
                Text = "Yazıcı Slotları (E1–E4)",
                Location = new Point(506, 8),
                Size = new Size(180, 16),
                Font = UiF(8f, true),
                ForeColor = UiMuted,
                BackColor = UiCard,
                TextAlign = ContentAlignment.MiddleCenter,
                UseMnemonic = false
            };
            pnlHeader.Controls.Add(lblPrinterSlots);

            Color[] defSlotCols = { Color.FromArgb(250, 204, 21), Color.FromArgb(220, 38, 38), Color.FromArgb(17, 24, 39), Color.White };
            for (int si = 0; si < 4; si++)
            {
                int slotIdx = si;
                printerSlotChips[si] = UiSwatch(pnlHeader, 528 + si * 36, 28, defSlotCols[si], (si + 1).ToString(), (s, e) => OnPrinterSlotChipClick(slotIdx), "");
            }
            RefreshPrinterSlotChips();

            const int segW = 118, segH = 32;
            SegmentTrack modeTrack = new SegmentTrack { Size = new Size(3 * segW + 8, segH + 8) };
            modeTrack.Location = new Point(clientW - UiMargin - modeTrack.Width, (headerH - modeTrack.Height) / 2);
            pnlHeader.Controls.Add(modeTrack);
            btnModeIsimli = UiButton(modeTrack, "İsimli Klips", "", ButtonKind.Segment, 4, 4, segW, segH);
            btnModeSirali = UiButton(modeTrack, "Sıralı Klips", "", ButtonKind.Segment, 4 + segW, 4, segW, segH);
            btnModeMarka = UiButton(modeTrack, "Marka Tipi", "", ButtonKind.Segment, 4 + 2 * segW, 4, segW, segH);
            btnModeIsimli.Click += (s, e) => SetMode(GeneratorMode.IsimliKlips);
            btnModeSirali.Click += (s, e) => SetMode(GeneratorMode.SiraliKlips);
            btnModeMarka.Click += (s, e) => SetMode(GeneratorMode.MarkaTipi);

            // ==========================================
            // ALT BAR: sade dosya eylemleri, sepet ve ana üretim
            // ==========================================
            BarPanel pnlFooter = new BarPanel { Dock = DockStyle.Bottom, Height = footerH, LineAtBottom = false };
            this.Controls.Add(pnlFooter);

            int fx = UiMargin;
            btnOpenOrca = UiButton(pnlFooter, "Orca", "", ButtonKind.Ghost, fx, 20, 68, 36); fx += 68 + 6;
            btnLoad3mf = UiButton(pnlFooter, "Yükle", "", ButtonKind.Ghost, fx, 20, 68, 36); fx += 68 + 6;
            btnHistory = UiButton(pnlFooter, "Geçmiş", "", ButtonKind.Ghost, fx, 20, 74, 36); fx += 74 + 6;
            btnContacts = UiButton(pnlFooter, "Rehber", "", ButtonKind.Ghost, fx, 20, 76, 36);

            btnOpenOrca.Click += BtnOpenOrca_Click;
            btnLoad3mf.Click += BtnLoad3mf_Click;
            btnHistory.Click += (s, e) => ShowPrintHistoryDialog();
            btnContacts.Click += (s, e) => ShowContactsDialog();
            uiTips.SetToolTip(btnOpenOrca, "Son üretilen dosyayı OrcaSlicer'da açar.");
            uiTips.SetToolTip(btnLoad3mf, "Daha önce üretilmiş tekli veya toplu .3mf dosyasının ayarlarını geri yükler.");
            uiTips.SetToolTip(btnHistory, "Eskiden basılan klipslerin listesini açar; tek tıkla tekrar yükleyip basabilirsiniz.");
            uiTips.SetToolTip(btnContacts, "Sürekli baskı yaptığınız kişilerin ad, telefon ve son ayarlarını saklayan rehberi açar.");

            btnGenerate = UiButton(pnlFooter, "3MF Oluştur", "", ButtonKind.Primary, clientW - UiMargin - 176, 14, 176, 48);
            btnGenerate.Font = UiF(10.5f, true);
            btnGenerate.Click += BtnGenerate_Click;

            btnOpenBasket = UiButton(pnlFooter, "Sepet (0)", "", ButtonKind.Secondary, btnGenerate.Left - 104 - 12, 18, 104, 40);
            btnAddToBasket = UiButton(pnlFooter, "Sepete Ekle", "", ButtonKind.Secondary, btnOpenBasket.Left - 112 - 8, 18, 112, 40);
            btnAddToBasket.Click += BtnAddToBasket_Click;
            btnOpenBasket.Click += (s, e) => SetBasketDrawer(!basketDrawerOpen);
            uiTips.SetToolTip(btnAddToBasket, "Aktif sekmedeki tasarımı baskı sepetine ekler.");
            uiTips.SetToolTip(btnOpenBasket, "Baskı sepetini açar / kapatır (Esc ile kapanır).");

            // ==========================================
            // SOL ÜST: ÜST YAZI
            // ==========================================
            grpTop = UiMakeCard("Üst Yazı", xL, yA);

            ToggleSwitch tgSoftG = new ToggleSwitch { Text = "Türkçe harf desteği" };
            chkSoftG = tgSoftG;
            grpTop.Controls.Add(chkSoftG);
            chkSoftG.Size = new Size(tgSoftG.PreferredW, 24);
            chkSoftG.Location = new Point(UiCardW - UiPad - chkSoftG.Width, 13);
            chkSoftG.CheckedChanged += (s, e) => UpdateFontPreview();
            uiTips.SetToolTip(chkSoftG, "Ğ, Ş, Ç, İ, Ö, Ü harflerini kopmayan tek parça (manifold) glif olarak üretir.");

            ToggleSwitch tgSpreadTop = new ToggleSwitch { Text = "Kısa yazıyı yay" };
            chkAutoSpreadTop = tgSpreadTop;
            grpTop.Controls.Add(chkAutoSpreadTop);
            chkAutoSpreadTop.Size = new Size(tgSpreadTop.PreferredW, 24);
            chkAutoSpreadTop.Location = new Point(chkSoftG.Left - chkAutoSpreadTop.Width - 10, 13);
            chkAutoSpreadTop.Checked = false;
            chkAutoSpreadTop.CheckedChanged += (s, e) => { SyncAutoSpreadGaps(); UpdateFontPreview(); };
            uiTips.SetToolTip(chkAutoSpreadTop, "Üst satır kısaysa harf aralığını otomatik açarak yaya yayar.");

            ModernButton btnQuickAddContact = UiButton(grpTop, "+ Rehbere Ekle", "", ButtonKind.Secondary, chkAutoSpreadTop.Left - 110 - 10, 13, 110, 24);
            btnQuickAddContact.Font = UiF(8f, true);
            btnQuickAddContact.Click += (s, e) => QuickAddCurrentToContacts();
            uiTips.SetToolTip(btnQuickAddContact, "Ana ekrandaki Ad Soyad, Telefon ve son ayarları tek tıkla Rehber'e kaydeder.");

            txtTopText = UiTextBox(grpTop, UiPad, UiRow[0], inW, 52, 13f);
            txtTopText.Text = "";
            txtTopText.TextChanged += TxtTopText_TextChanged;

            UiLabel(grpTop, "Yazı tipi", UiCol(0), UiRow[1], UiSpan(2));
            cmbFontTop = UiCombo(grpTop, UiCol(0), UiShellY(1), UiSpan(2), true);
            numTextHeightTop = UiNumber(grpTop, "Harf boyu", "mm", 2, 1, 2.00m, 9.00m, 3.40m, 2, 0.05m);
            numStretchTop = UiNumber(grpTop, "Dikey boy", "%", 3, 1, 70m, 180m, 100m, 0, 5m);
            numCharGapTop = UiNumber(grpTop, "Harf aralığı", "mm", 0, 2, -1.00m, 3.00m, 0.00m, 2, 0.05m);
            numWidthScaleTop = UiNumber(grpTop, "Kalınlık", "mm", 1, 2, 0.00m, 0.50m, 0.00m, 2, 0.02m);
            UiLabel(grpTop, "Font ara", UiCol(2), UiRow[2], UiColW);
            txtFontFilter = UiTextBox(grpTop, UiCol(2), UiShellY(2), UiColW);
            uiTips.SetToolTip(txtFontFilter, "Yazı tipi listelerini filtreler.");
            btnLoadCustomFont = UiButton(grpTop, "Font Ekle", "", ButtonKind.Secondary, UiCol(3), UiShellY(2), UiColW, UiShellH);
            btnLoadCustomFont.Click += BtnAddCustomFont_Click;
            uiTips.SetToolTip(btnLoadCustomFont, "Bilgisayardan .ttf / .otf yazı tipi ekler.");

            // ==========================================
            // SOL ALT: ALT YAZI
            // ==========================================
            grpBot = UiMakeCard("Alt Yazı", xL, yB);

            ToggleSwitch tgSpreadBot = new ToggleSwitch { Text = "Kısa yazıyı yay" };
            chkAutoSpreadBot = tgSpreadBot;
            grpBot.Controls.Add(chkAutoSpreadBot);
            chkAutoSpreadBot.Size = new Size(tgSpreadBot.PreferredW, 24);
            chkAutoSpreadBot.Location = new Point(UiCardW - UiPad - chkAutoSpreadBot.Width, 13);
            chkAutoSpreadBot.Checked = false;
            chkAutoSpreadBot.CheckedChanged += (s, e) => { SyncAutoSpreadGaps(); UpdateFontPreview(); };
            uiTips.SetToolTip(chkAutoSpreadBot, "Alt satır (telefon/numara) kısaysa harf aralığını otomatik açarak yaya yayar.");

            txtBotText = UiTextBox(grpBot, UiPad, UiRow[0], inW, 52, 13f);
            txtBotText.Text = "";
            txtBotText.TextChanged += TxtBotText_TextChanged;

            UiLabel(grpBot, "Yazı tipi", UiCol(0), UiRow[1], UiSpan(2));
            cmbFontBot = UiCombo(grpBot, UiCol(0), UiShellY(1), UiSpan(2), true);
            numTextHeightBot = UiNumber(grpBot, "Harf boyu", "mm", 2, 1, 2.00m, 9.00m, 3.40m, 2, 0.05m);
            numStretchBot = UiNumber(grpBot, "Dikey boy", "%", 3, 1, 70m, 180m, 100m, 0, 5m);
            numCharGapBot = UiNumber(grpBot, "Harf aralığı", "mm", 0, 2, -1.00m, 3.00m, 0.00m, 2, 0.05m);
            numWidthScaleBot = UiNumber(grpBot, "Kalınlık", "mm", 1, 2, 0.00m, 0.50m, 0.00m, 2, 0.02m);
            btnSyncFonts = UiButton(grpBot, "Üst fontu al", "", ButtonKind.Secondary, UiCol(2), UiShellY(2), UiColW, UiShellH);
            btnSyncFonts.Click += (s, e) =>
            {
                if (cmbFontTop.SelectedItem != null)
                {
                    cmbFontBot.SelectedItem = cmbFontTop.SelectedItem;
                    UpdateFontPreview();
                }
            };
            uiTips.SetToolTip(btnSyncFonts, "Alt yazıda da üst yazının yazı tipini kullanır.");
            btnOpenFontsFolder = UiButton(grpBot, "Fontlar", "", ButtonKind.Secondary, UiCol(3), UiShellY(2), UiColW, UiShellH);
            btnOpenFontsFolder.Click += BtnOpenFontsFolder_Click;
            uiTips.SetToolTip(btnOpenFontsFolder, "Font klasörünü açar.");

            // ==========================================
            // SOL ÜST (Sıralı): NUMARALAR
            // ==========================================
            grpSeqNums = UiMakeCard("Numaralar", xL, yA);
            grpSeqNums.Visible = false;

            UiLabel(grpSeqNums, "Hazır set", UiCol(0), UiRow[0], inW);
            int presetW = (inW - 4 * 8) / 5;
            int[] presetEnds = { 10, 20, 30, 40, 50 };
            ModernButton[] presets = new ModernButton[5];
            for (int i = 0; i < 5; i++)
            {
                int end = presetEnds[i];
                presets[i] = UiButton(grpSeqNums, "01-" + end.ToString("D2"), "", ButtonKind.Secondary, UiPad + i * (presetW + 8), UiShellY(0), presetW, UiShellH);
                presets[i].Click += (s, e) => SetSeqRange(1, end);
            }
            btnPreset10 = presets[0]; btnPreset20 = presets[1]; btnPreset30 = presets[2]; btnPreset40 = presets[3]; btnPreset50 = presets[4];
            ((ModernButton)btnPreset10).Active = true;

            numSeqStart = UiNumber(grpSeqNums, "Başlangıç", "", 0, 1, 1, 999, 1, 0, 1);
            numSeqStart.ValueChanged += (s, e) => UpdateSeqTotal();
            numSeqEnd = UiNumber(grpSeqNums, "Bitiş", "", 1, 1, 1, 999, 10, 0, 1);
            numSeqEnd.ValueChanged += (s, e) => UpdateSeqTotal();

            UiLabel(grpSeqNums, "Dişi + Erkek", UiCol(3), UiRow[1], UiColW);
            ToggleSwitch tgGender = new ToggleSwitch { Text = "Ekle (+2)", Checked = true };
            chkIncludeGender = tgGender;
            grpSeqNums.Controls.Add(chkIncludeGender);
            chkIncludeGender.Size = new Size(UiColW, UiShellH);
            chkIncludeGender.Location = new Point(UiCol(3), UiShellY(1));
            chkIncludeGender.CheckedChanged += (s, e) => UpdateSeqTotal();
            uiTips.SetToolTip(chkIncludeGender, "Sete DİŞİ ve ERKEK yazılı 2 ekstra klips ekler.");

            UiLabel(grpSeqNums, "Tekil no (boşsa aralık)", UiCol(0), UiRow[2], 238);
            txtSeqCustom = UiTextBox(grpSeqNums, UiCol(0), UiShellY(2), 238, UiShellH, 10f);
            txtSeqCustom.TextChanged += (s, e) => UpdateSeqTotal();
            txtSeqCustom.Enter += (s, e) => UpdateSeqPresetButtons();
            txtSeqCustom.Leave += (s, e) => UpdateSeqPresetButtons();
            uiTips.SetToolTip(txtSeqCustom, "Kaybolan/kırılan numaralar için virgül veya boşlukla yazın (ör. 08 veya 03, 08, 15).\nDoluysa Başlangıç-Bitiş yerine sadece bunlar basılır.");

            lblSeqTotalCount = new PillLabel { Location = new Point(UiPad + 248, UiShellY(2)), Size = new Size(inW - 248, UiShellH), Font = UiF(8.75f, true) };
            grpSeqNums.Controls.Add(lblSeqTotalCount);

            // ==========================================
            // SOL ALT (Sıralı): YAZI TİPİ
            // ==========================================
            grpSeqFont = UiMakeCard("Yazı Tipi", xL, yB);
            grpSeqFont.Visible = false;

            ToggleSwitch tgSpreadSeq = new ToggleSwitch { Text = "Kısa yazıyı yay" };
            chkAutoSpreadSeq = tgSpreadSeq;
            grpSeqFont.Controls.Add(chkAutoSpreadSeq);
            chkAutoSpreadSeq.Size = new Size(tgSpreadSeq.PreferredW, 24);
            chkAutoSpreadSeq.Location = new Point(UiCardW - UiPad - chkAutoSpreadSeq.Width, 13);
            chkAutoSpreadSeq.Checked = false;
            chkAutoSpreadSeq.CheckedChanged += (s, e) => { SyncAutoSpreadGaps(); UpdateFontPreview(); };
            uiTips.SetToolTip(chkAutoSpreadSeq, "Sıralı numara kısaysa harf aralığını otomatik açarak yaya yayar.");

            UiLabel(grpSeqFont, "Yazı tipi", UiCol(0), UiRow[0], UiSpan(2));
            cmbSeqFont = UiCombo(grpSeqFont, UiCol(0), UiShellY(0), UiSpan(2), true);
            cmbSeqFont.SelectedIndexChanged += (s, e) => UpdateFontPreview();
            UiLabel(grpSeqFont, "Font ara", UiCol(2), UiRow[0], UiColW);
            txtSeqFontFilter = UiTextBox(grpSeqFont, UiCol(2), UiShellY(0), UiColW);
            btnSeqLoadCustomFont = UiButton(grpSeqFont, "Font Ekle", "", ButtonKind.Secondary, UiCol(3), UiShellY(0), UiColW, UiShellH);
            btnSeqLoadCustomFont.Click += BtnAddCustomFont_Click;

            numSeqHeight = UiNumber(grpSeqFont, "Harf boyu", "mm", 0, 1, 2.00m, 9.00m, 7.00m, 2, 0.05m);
            numSeqStretch = UiNumber(grpSeqFont, "Dikey boy", "%", 1, 1, 70m, 180m, 100m, 0, 5m);
            numSeqGap = UiNumber(grpSeqFont, "Harf aralığı", "mm", 2, 1, -1.00m, 3.00m, 0.00m, 2, 0.05m);
            numSeqWidth = UiNumber(grpSeqFont, "Kalınlık", "mm", 3, 1, 0.00m, 0.50m, 0.00m, 2, 0.02m);
            numSeqHeight.ValueChanged += (s, e) => UpdateFontPreview();
            numSeqStretch.ValueChanged += (s, e) => UpdateFontPreview();
            numSeqGap.ValueChanged += (s, e) => UpdateFontPreview();
            numSeqWidth.ValueChanged += (s, e) => UpdateFontPreview();

            Label lblSeqHint = UiLabel(grpSeqFont, "Numara, 9 mm klipsin tam ortasına tek satır olarak yazılır.", UiPad, UiShellY(2) + 6, inW);

            // ==========================================
            // SAĞ ÜST: ÖNİZLEME
            // ==========================================
            grpPreview = UiMakeCard("Önizleme", xR, yA);

            ModernButton btn3DPreview = UiButton(grpPreview, "3D Önizle", "", ButtonKind.Secondary, UiCardW - UiPad - 84, 13, 84, 24);
            btn3DPreview.Font = UiF(8f, true);
            btn3DPreview.Click += (s, e) => ShowProjectPreview();
            uiTips.SetToolTip(btn3DPreview, "Üretilecek tablaları ve klipsleri 3D önizlemede gösterir.");

            lblScaleInfo = new Label
            {
                Location = new Point(105, 20),
                Size = new Size(btn3DPreview.Left - 113, 18),
                Font = UiF(8.5f),
                ForeColor = UiMuted,
                TextAlign = ContentAlignment.TopRight,
                UseMnemonic = false,
                AutoEllipsis = true
            };
            grpPreview.Controls.Add(lblScaleInfo);

            pnlFontPreview = new DoubleBufferedPanel
            {
                Location = new Point(UiPad, UiRow[0]),
                Size = new Size(inW, UiCardH - UiRow[0] - UiPad - 26),
                BackColor = UiCard
            };
            pnlFontPreview.Paint += PnlFontPreview_Paint;
            grpPreview.Controls.Add(pnlFontPreview);

            lblPreviewSummary = new PillLabel
            {
                Location = new Point(UiPad, UiCardH - UiPad - 20),
                Size = new Size(inW, 24),
                Font = UiF(8.25f, true),
                TextAlign = ContentAlignment.MiddleLeft
            };
            grpPreview.Controls.Add(lblPreviewSummary);

            // ==========================================
            // SAĞ ALT: BASKI AYARLARI (sadeleştirilmiş 3 satır)
            // ==========================================
            grpParams = UiMakeCard("Baskı Ayarları", xR, yB);

            selectedBakPath = GetDefaultBakPath("BOS_KLIPS_9MM.3mf.bak");
            numEmboss = new NumericUpDown { Minimum = 0.00m, Maximum = 1.00m, DecimalPlaces = 2, Increment = 0.05m, Value = 0.20m };
            numEmbed = new NumericUpDown { Minimum = 0.30m, Maximum = 1.00m, DecimalPlaces = 2, Increment = 0.05m, Value = 0.60m };
            numChamfer = new NumericUpDown { Minimum = 0m, Maximum = 60m, DecimalPlaces = 0, Increment = 5m, Value = 0m };

            btnAdvancedGeo = UiButton(grpParams, "Gelişmiş", "", ButtonKind.Secondary, UiCardW - UiPad - 76, 13, 76, 24);
            btnAdvancedGeo.Font = UiF(8f, true);
            btnAdvancedGeo.Click += (s, e) => ShowAdvancedGeometryDialog();
            uiTips.SetToolTip(btnAdvancedGeo, "Kabartma, Gömülme, Sarkma pahı ve özel .3mf.bak şablon dosyası ayarları.");

            btnColorTemp = UiButton(grpParams, "Renk Isısı", "", ButtonKind.Secondary, btnAdvancedGeo.Left - 84 - 6, 13, 84, 24);
            btnColorTemp.Font = UiF(8f, true);
            btnColorTemp.Click += (s, e) => ShowColorTempOverridesDialog();
            RefreshColorTempButtonState();

            chkNoBrim = new ToggleSwitch { Text = "Brimsiz" };
            grpParams.Controls.Add(chkNoBrim);
            chkNoBrim.Size = new Size(chkNoBrim.PreferredW, 24);
            chkNoBrim.Location = new Point(btnColorTemp.Left - chkNoBrim.Width - 10, 13);
            chkNoBrim.CheckedChanged += (s, e) => UpdatePreviewSummary();
            uiTips.SetToolTip(chkNoBrim, "PLA ve PLA (3 Duvar) için brimi kapatır ve ilk katmanı yavaş (22 mm/s, 68°C tabla) basar. PETG'lerde zaten kapalıdır.");

            lblColorCount = new Label
            {
                Location = new Point(chkNoBrim.Left - 86 - 10, 13),
                Size = new Size(86, 24),
                Font = UiF(8.25f, true),
                ForeColor = Color.FromArgb(185, 28, 28),
                BackColor = Color.FromArgb(254, 226, 226),
                TextAlign = ContentAlignment.MiddleCenter,
                Text = "5 / 4 RENK!",
                Visible = false,
                UseMnemonic = false
            };
            grpParams.Controls.Add(lblColorCount);
            uiTips.SetToolTip(lblColorCount, "Snapmaker U1 maksimum 4 renk destekler.");

            // SATIR 0: Malzeme, Katman, Yükseklik, Baskı Hızı
            Label lblMat = UiLabel(grpParams, "Malzeme", UiCol(0), UiRow[0], UiColW);
            cmbMaterial = UiCombo(grpParams, UiCol(0), UiShellY(0), UiColW);
            cmbMaterial.Items.Add("PLA");
            cmbMaterial.Items.Add("PLA (3 Duvar)");
            cmbMaterial.Items.Add("PETG");
            cmbMaterial.Items.Add("PETG HIZLI");
            cmbMaterial.SelectedIndex = 0;
            cmbMaterial.SelectedIndexChanged += (s, e) =>
            {
                RefreshColorTempButtonState();
                if (cmbMaterial.SelectedItem != null)
                {
                    string m = cmbMaterial.SelectedItem.ToString();
                    if (chkNoBrim != null && m.StartsWith("PETG", StringComparison.OrdinalIgnoreCase)) chkNoBrim.Checked = true;
                    if (string.Equals(m, "PETG HIZLI", StringComparison.OrdinalIgnoreCase))
                    {
                        if (cmbLayerHeight != null) SetSelectedLayerHeight(0.16);
                        if (rbSpeedFast != null) rbSpeedFast.Checked = true;
                    }
                }
                UpdatePreviewSummary();
            };
            string matTip =
                "• PLA: 3 duvar (wall_loops=3) · 205°C (ilk 215°C) · %100 fan · 0.93 akış · 16 mm³/s · Hızlı: 80/50/300 mm/s · Brim açık\n" +
                "• PLA (3 Duvar): 3 duvar (wall_loops=3, sağlam) · 215°C (ilk 220°C) · %50-65 fan · 0.93 akış · 16 mm³/s · Hızlı: 80/50/300 mm/s · Brim açık\n" +
                "• PETG: 3 duvar (sağlam) · 235°C (ilk 240°C) · 75/80°C tabla · %10-30 fan · 0.93 akış · Rahatlatılmış kilit · Hızlı: 80/50/300 mm/s · Brim kapalı\n" +
                "• PETG HIZLI: 3 duvar (sağlam) · 240°C (ilk 240°C) · 75/80°C tabla · %15-35 fan · 0.93 akış · Rahatlatılmış kilit · Dış duvar: 105 mm/s, Küçük çevre: 65 mm/s · Varsayılan 0.16 mm · Brim kapalı";
            uiTips.SetToolTip(cmbMaterial, matTip);
            if (cmbMaterial.Parent != null) uiTips.SetToolTip(cmbMaterial.Parent, matTip);
            uiTips.SetToolTip(lblMat, matTip);

            UiLabel(grpParams, "Katman", UiCol(1), UiRow[0], UiColW);
            cmbLayerHeight = UiCombo(grpParams, UiCol(1), UiShellY(0), UiColW);
            cmbLayerHeight.Items.AddRange(new object[] { "0.12 mm", "0.16 mm", "0.20 mm" });
            cmbLayerHeight.SelectedIndex = 0;
            cmbLayerHeight.SelectedIndexChanged += (s, e) => UpdatePreviewSummary();
            uiTips.SetToolTip(cmbLayerHeight, "Tüm malzemeler (PLA, PLA (3 Duvar), PETG, PETG HIZLI) ve tüm modlar için katman yüksekliği.");

            UiLabel(grpParams, "Yükseklik", UiCol(2), UiRow[0], UiColW);
            cmbModelHeight = UiCombo(grpParams, UiCol(2), UiShellY(0), UiColW);
            cmbModelHeight.Items.AddRange(new object[] { "9 mm (Çift)", "8 mm (Çift)", "Paçasız 6 mm", "4.5 mm (Tek)", "4 mm (Tek)" });
            cmbModelHeight.SelectedIndex = 0;
            cmbModelHeight.SelectedIndexChanged += (s, e) => UpdateHeightDependentUI();
            uiTips.SetToolTip(cmbModelHeight, "8-9 mm: 2 tablalı (Düz + Çift Şerit). Paçasız 6 mm: 6 mm yükseklik + %85 çap (2 tabla). 4-4.5 mm: Tek tablalı düz renk ve tek ortalı yazı.");

            UiLabel(grpParams, "Baskı hızı", UiCol(3), UiRow[0], UiColW);
            SegmentTrack speedTrack = new SegmentTrack { Location = new Point(UiCol(3), UiShellY(0)), Size = new Size(UiColW, UiShellH) };
            grpParams.Controls.Add(speedTrack);
            int halfSp = (UiColW - 6) / 2;
            rbSpeedFast = new SegmentRadio { Text = "Hızlı", Location = new Point(3, 3), Size = new Size(halfSp, UiShellH - 6), Checked = true, Font = UiF(8.5f) };
            rbSpeedSlow = new SegmentRadio { Text = "Yavaş", Location = new Point(3 + halfSp, 3), Size = new Size(halfSp, UiShellH - 6), Font = UiF(8.5f) };
            speedTrack.Controls.Add(rbSpeedFast);
            speedTrack.Controls.Add(rbSpeedSlow);
            rbSpeedFast.CheckedChanged += (s, e) => UpdatePreviewSummary();
            rbSpeedSlow.CheckedChanged += (s, e) => UpdatePreviewSummary();
            uiTips.SetToolTip(rbSpeedFast, "Standart hızlar: 50 / 80 / 300 mm/s");
            uiTips.SetToolTip(rbSpeedSlow, "Yavaş ve güvenli ilk katman: 18 / 30 / 45 mm/s");

            // SATIR 1: Renk şablonu (2 sütun) ve 4-Renk Kombinasyon (2 sütun)
            UiLabel(grpParams, "Renk şablonu", UiCol(0), UiRow[1], UiSpan(2));
            cmbColorPresets = UiCombo(grpParams, UiCol(0), UiShellY(1), UiSpan(2));
            cmbColorPresets.SelectedIndexChanged += CmbColorPresets_SelectedIndexChanged;
            RefreshColorPresetsFromPrinterSlots(false);

            ModernButton btnQuickCombo = UiButton(grpParams, "4-Renk Kombinasyon", "", ButtonKind.Secondary, UiCol(2), UiShellY(1), UiSpan(2), UiShellH);
            btnQuickCombo.Font = UiF(9f, true);
            btnQuickCombo.IsFourColorBadge = true;
            btnQuickCombo.Click += (s, e) => ShowColorCombinatorDialog();
            uiTips.SetToolTip(btnQuickCombo, "4 renkli akıllı kombinasyon üreticisini açar (Sepete ekler).");

            // SATIR 2: Düz Renkler (Çerçeveli), Çift Şerit Renkler (Çerçeveli)
            UiLabel(grpParams, "Düz: Zemin / Yazı", UiCol(0), UiRow[2], 150);
            pnlFlatColorBox = new DoubleBufferedPanel
            {
                Location = new Point(UiCol(0), UiShellY(2) - 3),
                Size = new Size(128, UiShellH + 6),
                BackColor = Color.FromArgb(248, 250, 252)
            };
            pnlFlatColorBox.Paint += (s, e) =>
            {
                e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
                using (GraphicsPath gp = UiRound(new RectangleF(0.5f, 0.5f, pnlFlatColorBox.Width - 1.5f, pnlFlatColorBox.Height - 1.5f), 9f))
                using (Pen pn = new Pen(UiField, 1f))
                {
                    e.Graphics.DrawPath(pn, gp);
                }
            };
            grpParams.Controls.Add(pnlFlatColorBox);
            btnColorFlatBg = UiSwatch(pnlFlatColorBox, 6, 3, flatBgColor, "Z", BtnColorFlatBg_Click, "Düz Klips Zemin Rengi (Tabla 1)");
            btnColorFlatText = UiSwatch(pnlFlatColorBox, 46, 3, flatTextColor, "Y", BtnColorFlatText_Click, "Düz Klips Yazı Rengi (Tabla 1)");
            btnSwapFlatColors = UiButton(pnlFlatColorBox, "", "", ButtonKind.Secondary, 86, 3, UiShellH, UiShellH);
            btnSwapFlatColors.Click += (s, e) => SetColors(flatTextColor, flatBgColor, dualBotColor, dualTopColor, dualTextColor, true);
            uiTips.SetToolTip(btnSwapFlatColors, "Düz klips zemin ve yazı renklerini yer değiştirir.");

            int dualStartX = UiCol(0) + 148;
            lblDualColors = UiLabel(grpParams, "Çift: Alt / Üst / Yazı", dualStartX, UiRow[2], 200);
            pnlDualColorBox = new DoubleBufferedPanel
            {
                Location = new Point(dualStartX, UiShellY(2) - 3),
                Size = new Size(168, UiShellH + 6),
                BackColor = Color.FromArgb(248, 250, 252)
            };
            pnlDualColorBox.Paint += (s, e) =>
            {
                e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
                using (GraphicsPath gp = UiRound(new RectangleF(0.5f, 0.5f, pnlDualColorBox.Width - 1.5f, pnlDualColorBox.Height - 1.5f), 9f))
                using (Pen pn = new Pen(UiField, 1f))
                {
                    e.Graphics.DrawPath(pn, gp);
                }
            };
            grpParams.Controls.Add(pnlDualColorBox);
            btnColorDualBot = UiSwatch(pnlDualColorBox, 6, 3, dualBotColor, "A", BtnColorDualBot_Click, "Çift Renk Alt Şerit Rengi (Tabla 2)");
            btnColorDualTop = UiSwatch(pnlDualColorBox, 46, 3, dualTopColor, "Ü", BtnColorDualTop_Click, "Çift Renk Üst Şerit Rengi (Tabla 2)");
            btnColorDualText = UiSwatch(pnlDualColorBox, 86, 3, Color.FromArgb(241, 245, 249), "Ç", BtnColorDualText_Click, "Çift Renkli Klips Yazı Rengi (Varsayılan: Çapraz / İsterseniz 3. renk seçin)");
            btnSwapColors = UiButton(pnlDualColorBox, "", "", ButtonKind.Secondary, 126, 3, UiShellH, UiShellH);
            btnSwapColors.Click += BtnSwapColors_Click;
            uiTips.SetToolTip(btnSwapColors, "Çift şerit renklerini (Alt ve Üst) yer değiştirir.");

            // ==========================================
            // İŞLEM GÜNLÜĞÜ: sağda açılan panel, pencere genişler ve içerik yerinde kalır
            // ==========================================
            baseClientW = clientW;
            int drawerH = clientH - headerH - footerH;
            logDrawer = new DrawerPanel { Bounds = new Rectangle(clientW, headerH, LogDrawerW, drawerH), Visible = false };
            this.Controls.Add(logDrawer);

            Label lblLogTitle = new Label
            {
                Text = "İşlem Günlüğü",
                Location = new Point(UiMargin, 22),
                AutoSize = true,
                Font = UiF(11f, true),
                ForeColor = UiText,
                BackColor = UiCard,
                UseMnemonic = false
            };
            logDrawer.Controls.Add(lblLogTitle);

            int lbx = LogDrawerW - UiMargin - 32;
            ModernButton btnLogClose = UiButton(logDrawer, "", "\uE711", ButtonKind.Ghost, lbx, 16, 32, 32);
            btnLogClose.Click += (s, e) => SetLogDrawer(false);
            uiTips.SetToolTip(btnLogClose, "Kapat (Esc)");
            ModernButton btnLogClear = UiButton(logDrawer, "", "\uE74D", ButtonKind.Ghost, lbx - 36, 16, 32, 32);
            btnLogClear.Click += (s, e) => txtLog.Clear();
            uiTips.SetToolTip(btnLogClear, "Temizle");
            ModernButton btnLogCopy = UiButton(logDrawer, "", "\uE8C8", ButtonKind.Ghost, lbx - 72, 16, 32, 32);
            btnLogCopy.Click += (s, e) => { if (txtLog.TextLength > 0) Clipboard.SetText(txtLog.Text); };
            uiTips.SetToolTip(btnLogCopy, "Tümünü kopyala");

            Panel logHost = new Panel
            {
                Location = new Point(UiMargin, 62),
                Size = new Size(LogDrawerW - 2 * UiMargin, drawerH - 62 - UiMargin),
                Padding = new Padding(12, 10, 4, 10),
                BackColor = Color.FromArgb(248, 250, 252)
            };
            logHost.Paint += (s, e) =>
            {
                using (Pen pn = new Pen(UiBorder)) e.Graphics.DrawRectangle(pn, 0, 0, logHost.Width - 1, logHost.Height - 1);
            };
            logDrawer.Controls.Add(logHost);
            txtLog = new TextBox
            {
                Multiline = true,
                ReadOnly = true,
                WordWrap = true,
                ScrollBars = ScrollBars.Vertical,
                Font = new Font("Consolas", 8.5f),
                BackColor = Color.FromArgb(248, 250, 252),
                ForeColor = UiTextSoft,
                BorderStyle = BorderStyle.None,
                Dock = DockStyle.Fill
            };
            logHost.Controls.Add(txtLog);
            IntPtr forceLogHandle = txtLog.Handle;   // gizliyken de arka plan iş parçacığından güvenle yazılabilsin

            logDrawerTimer = new Timer { Interval = 12 };
            logDrawerTimer.Tick += LogDrawerTimer_Tick;
            this.KeyPreview = true;
            this.KeyDown += (s, e) =>
            {
                if (e.KeyCode == Keys.Escape && (logDrawerOpen || basketDrawerOpen)) { SetLogDrawer(false); SetBasketDrawer(false); e.Handled = true; }
            };

            // ==========================================
            // BASKI SEPETİ ÇEKMECESİ (sağda açılan panel)
            // ==========================================
            basketDrawer = new DrawerPanel { Bounds = new Rectangle(clientW, headerH, BasketDrawerW, drawerH), Visible = false };
            this.Controls.Add(basketDrawer);

            Label lblBasketTitle = new Label
            {
                Text = "Baskı Sepeti",
                Location = new Point(UiMargin, 20),
                AutoSize = true,
                Font = UiF(11f, true),
                ForeColor = UiText,
                BackColor = UiCard,
                UseMnemonic = false
            };
            basketDrawer.Controls.Add(lblBasketTitle);

            ModernButton btnBasketClose = UiButton(basketDrawer, "", "\uE711", ButtonKind.Ghost, BasketDrawerW - UiMargin - 32, 16, 32, 32);
            btnBasketClose.Click += (s, e) => SetBasketDrawer(false);
            ModernButton btnBasketClear = UiButton(basketDrawer, "", "\uE74D", ButtonKind.Ghost, BasketDrawerW - UiMargin - 68, 16, 32, 32);
            btnBasketClear.Click += (s, e) => { basketItems.Clear(); RefreshBasketUi(); };
            uiTips.SetToolTip(btnBasketClear, "Sepeti temizle");

            int halfW = (BasketDrawerW - 2 * UiMargin - 6) / 2;
            ModernButton btnCombinator = UiButton(basketDrawer, "4-Renk Kombin", "", ButtonKind.Secondary, UiMargin, 54, halfW, 34);
            btnCombinator.IsFourColorBadge = true;
            btnCombinator.Click += (s, e) => ShowColorCombinatorDialog();
            ModernButton btnBasketAdd3mf = UiButton(basketDrawer, "+ .3mf Ekle", "", ButtonKind.Secondary, UiMargin + halfW + 6, 54, BasketDrawerW - 2 * UiMargin - halfW - 6, 34);
            btnBasketAdd3mf.Click += BtnBasketAdd3mf_Click;
            uiTips.SetToolTip(btnBasketAdd3mf, "Bir veya daha fazla .3mf dosyasındaki tüm klipsleri mevcut sepete ekler.");

            lstBasket = new ListBox
            {
                Location = new Point(UiMargin, 96),
                Size = new Size(BasketDrawerW - 2 * UiMargin, drawerH - 220),
                Font = UiF(8.75f),
                BackColor = Color.FromArgb(248, 250, 252),
                ForeColor = UiText,
                BorderStyle = BorderStyle.FixedSingle,
                IntegralHeight = false,
                DrawMode = DrawMode.OwnerDrawFixed,
                ItemHeight = 28
            };
            lstBasket.DrawItem += (s, e) =>
            {
                if (e.Index < 0 || e.Index >= basketItems.Count) return;
                e.DrawBackground();
                var it = basketItems[e.Index];
                Color c1 = ColorTranslator.FromHtml(it.Color1Hex);
                Color c2 = ColorTranslator.FromHtml(it.Color2Hex);
                Color sw2 = (!it.IsTwoColorBody && it.Mode == GeneratorMode.SiraliKlips)
                    ? ColorTranslator.FromHtml(it.Color3Hex)
                    : c2;
                DrawColorSwatch(e.Graphics, e.Bounds.X + 6, e.Bounds.Y + 4, 20, it.IsTwoColorBody, c1, sw2);
                Color txtCol = (e.State & DrawItemState.Selected) != 0 ? SystemColors.HighlightText : UiText;
                TextRenderer.DrawText(e.Graphics, it.SummaryLine(), e.Font,
                    new Rectangle(e.Bounds.X + 32, e.Bounds.Y, e.Bounds.Width - 36, e.Bounds.Height),
                    txtCol, TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix);
                e.DrawFocusRectangle();
            };
            basketDrawer.Controls.Add(lstBasket);

            int bRowY = drawerH - 116;
            bool isSyncingBasketQty = false;
            ModernButton btnQtyMinus = UiButton(basketDrawer, "-1", "", ButtonKind.Secondary, UiMargin, bRowY, 42, 30);
            NumericUpDown numBasketQty = new NumericUpDown
            {
                Location = new Point(UiMargin + 46, bRowY + 2),
                Size = new Size(68, 26),
                Minimum = 1,
                Maximum = 500,
                Value = 1,
                Font = UiF(9.5f),
                TextAlign = HorizontalAlignment.Center
            };
            basketDrawer.Controls.Add(numBasketQty);
            ModernButton btnQtyPlus = UiButton(basketDrawer, "+1", "", ButtonKind.Secondary, UiMargin + 118, bRowY, 42, 30);
            ModernButton btnBasketDel = UiButton(basketDrawer, "Sil", "", ButtonKind.Secondary, UiMargin + 166, bRowY, 50, 30);
            uiTips.SetToolTip(numBasketQty, "Seçili kalemin adetini doğrudan elle yazabilirsiniz.");

            lstBasket.SelectedIndexChanged += (s, e) =>
            {
                int idx = lstBasket.SelectedIndex;
                if (idx >= 0 && idx < basketItems.Count)
                {
                    isSyncingBasketQty = true;
                    numBasketQty.Value = Math.Max(1, Math.Min(500, basketItems[idx].Quantity));
                    isSyncingBasketQty = false;
                }
            };
            Action applyManualBasketQty = () =>
            {
                if (isSyncingBasketQty) return;
                int idx = lstBasket.SelectedIndex;
                if (idx < 0 || idx >= basketItems.Count) return;
                int v = (int)numBasketQty.Value;
                if (basketItems[idx].Quantity != v)
                {
                    isSyncingBasketQty = true;
                    basketItems[idx].Quantity = v;
                    RefreshBasketUi(idx);
                    isSyncingBasketQty = false;
                }
            };
            numBasketQty.ValueChanged += (s, e) => applyManualBasketQty();
            numBasketQty.KeyDown += (s, e) =>
            {
                if (e.KeyCode == Keys.Enter)
                {
                    e.SuppressKeyPress = true;
                    int parsed;
                    if (int.TryParse(numBasketQty.Text.Trim(), out parsed))
                        numBasketQty.Value = Math.Max(1, Math.Min(500, parsed));
                    applyManualBasketQty();
                }
            };
            numBasketQty.Leave += (s, e) => applyManualBasketQty();

            btnQtyMinus.Click += (s, e) => { int idx = lstBasket.SelectedIndex; if (idx >= 0 && basketItems[idx].Quantity > 1) { basketItems[idx].Quantity--; RefreshBasketUi(idx); } };
            btnQtyPlus.Click += (s, e) => { int idx = lstBasket.SelectedIndex; if (idx >= 0) { basketItems[idx].Quantity++; RefreshBasketUi(idx); } };
            btnBasketDel.Click += (s, e) => { int idx = lstBasket.SelectedIndex; if (idx >= 0) { basketItems.RemoveAt(idx); RefreshBasketUi(Math.Min(idx, basketItems.Count - 1)); } };

            lblBasketSummary = new Label
            {
                Location = new Point(UiMargin + 222, bRowY + 6),
                Size = new Size(BasketDrawerW - 2 * UiMargin - 222, 20),
                Font = UiF(8.5f, true),
                ForeColor = UiMuted,
                BackColor = UiCard,
                TextAlign = ContentAlignment.MiddleRight,
                Text = "0 klips"
            };
            basketDrawer.Controls.Add(lblBasketSummary);

            int bGenW = BasketDrawerW - 2 * UiMargin - 104;
            ModernButton btnBasket3D = UiButton(basketDrawer, "3D Önizle", "", ButtonKind.Secondary, UiMargin, drawerH - 76, 96, 46);
            btnBasket3D.Click += (s, e) =>
            {
                if (basketItems.Count == 0) { MessageBox.Show("Sepet boş.", "Uyarı", MessageBoxButtons.OK, MessageBoxIcon.Warning); return; }
                string bakPath = selectedBakPath;
                if (!File.Exists(bakPath)) { MessageBox.Show("Şablon dosyası bulunamadı:\n" + bakPath, "Hata", MessageBoxButtons.OK, MessageBoxIcon.Error); return; }
                var snap = new List<BasketItem>(basketItems);
                ShowProjectPreview((outP, lg) => ExecuteBasketGeneration(snap, bakPath, outP, lg), "Baskı Sepeti", () => BtnGenerateBasket_Click(this, EventArgs.Empty));
            };
            ModernButton btnGenerateBasket = UiButton(basketDrawer, "Sepetten Tek 3MF Oluştur", "", ButtonKind.Primary, UiMargin + 104, drawerH - 76, bGenW, 46);
            btnGenerateBasket.Click += BtnGenerateBasket_Click;

            // Anlık önizleme bağlantıları
            cmbFontTop.SelectedIndexChanged += (s, e) => UpdateFontPreview();
            cmbFontBot.SelectedIndexChanged += (s, e) => UpdateFontPreview();
            numTextHeightTop.ValueChanged += (s, e) => UpdateFontPreview();
            numTextHeightBot.ValueChanged += (s, e) => UpdateFontPreview();
            numStretchTop.ValueChanged += (s, e) => UpdateFontPreview();
            numStretchBot.ValueChanged += (s, e) => UpdateFontPreview();
            numCharGapTop.ValueChanged += (s, e) => UpdateFontPreview();
            numCharGapBot.ValueChanged += (s, e) => UpdateFontPreview();
            numWidthScaleTop.ValueChanged += (s, e) => UpdateFontPreview();
            numWidthScaleBot.ValueChanged += (s, e) => UpdateFontPreview();

            // Font listesini başlat
            InitFontLists(cmbFontTop, cmbFontBot, cmbSeqFont, txtFontFilter, txtSeqFontFilter, "Trebuchet MS", "Trebuchet MS");

            // Son oturumdaki ayarları otomatik yükle (harf boyu, aralık, dikey boy dahil korunur)
            LoadLastSettings();
            SetMode(currentMode);
            UpdateSeqTotal();
            UpdateFontPreview();

            this.FormClosing += (s, e) => SaveLastSettings();

            AppendLog("Program hazır. Üst bardan klips tipini seçin: İsimli Klips, Sıralı Klips veya Marka Tipi.");
            AppendLog("Baskı ayarları: Brim = outer 2mm / 0.14 gap, İlk Katman = 18 mm/s, Prime Tower = kompakt 22mm, Tam 2 Filament.");
        }

        /// <summary>
        /// Her açılışta sabit başlayan ayarlar (son oturumdan hatırlanmaz):
        /// harf aralığı 0, kalınlık 0, dikey boy %100, kabartma 0.20, gömülme 0.60, pah 0.
        /// "Ayar Yükle" ile bir .3mf'den yüklenen ayarlar ise olduğu gibi uygulanır.
        /// </summary>
        private void ResetPerJobSettings()
        {
            numCharGapTop.Value = 0m; numCharGapBot.Value = 0m; numSeqGap.Value = 0m;
            numWidthScaleTop.Value = 0m; numWidthScaleBot.Value = 0m; numSeqWidth.Value = 0m;
            numStretchTop.Value = 100m; numStretchBot.Value = 100m; numSeqStretch.Value = 100m;
            numEmboss.Value = 0.20m;
            numEmbed.Value = 0.60m;
            numChamfer.Value = 0m;
        }

        private string GenerateButtonText()
        {
            if (currentMode == GeneratorMode.SiraliKlips) return "Sıralı Klips Oluştur";
            if (currentMode == GeneratorMode.MarkaTipi) return "Marka Tipi Oluştur";
            return "3MF Oluştur";
        }

        private List<string> ParseSeqCustomLabels()
        {
            return txtSeqCustom != null ? BuildCustomLabels(txtSeqCustom.Text) : new List<string>();
        }

        private void UpdateSeqPresetButtons()
        {
            if (btnPreset10 == null) return;
            bool customEmpty = (txtSeqCustom == null || string.IsNullOrWhiteSpace(txtSeqCustom.Text));
            bool customFocused = (txtSeqCustom != null && txtSeqCustom.Focused);
            bool customActive = !customEmpty || customFocused;
            int s = numSeqStart != null ? (int)numSeqStart.Value : 1;
            int e = numSeqEnd != null ? (int)numSeqEnd.Value : 10;
            bool isBase1 = !customActive && s == 1;
            ((ModernButton)btnPreset10).Active = isBase1 && e == 10;
            ((ModernButton)btnPreset20).Active = isBase1 && e == 20;
            ((ModernButton)btnPreset30).Active = isBase1 && e == 30;
            ((ModernButton)btnPreset40).Active = isBase1 && e == 40;
            ((ModernButton)btnPreset50).Active = isBase1 && e == 50;
            if (txtSeqCustom != null)
            {
                Color bg = customActive ? Color.FromArgb(219, 234, 254) : UiCard;
                txtSeqCustom.BackColor = bg;
                txtSeqCustom.ForeColor = customActive ? Color.FromArgb(30, 64, 175) : UiText;
                txtSeqCustom.Font = UiF(10f, !customEmpty);
                if (txtSeqCustom.Parent != null)
                {
                    txtSeqCustom.Parent.BackColor = bg;
                    txtSeqCustom.Parent.Invalidate();
                }
            }
        }

        private void SetSeqRange(int start, int end)
        {
            if (txtSeqCustom != null && txtSeqCustom.Text.Length > 0) txtSeqCustom.Text = "";
            numSeqStart.Value = start;
            numSeqEnd.Value = end;
            UpdateSeqTotal();
            UpdateSeqPresetButtons();
        }

        private double GetSelectedModelHeightMm()
        {
            if (cmbModelHeight == null || cmbModelHeight.SelectedItem == null) return 9.00;
            string s = cmbModelHeight.SelectedItem.ToString();
            if (s.IndexOf("8", StringComparison.Ordinal) >= 0) return 8.00;
            if (s.IndexOf("6", StringComparison.Ordinal) >= 0) return 6.00;
            if (s.IndexOf("4.5", StringComparison.Ordinal) >= 0) return 4.50;
            if (s.IndexOf("4", StringComparison.Ordinal) >= 0) return 4.00;
            return 9.00;
        }

        private void SetSelectedModelHeightMm(double h)
        {
            if (cmbModelHeight == null || cmbModelHeight.Items.Count < 5) return;
            double nh = NormalizeModelHeightMm(h);
            if (Math.Abs(nh - 8.00) < 0.05) cmbModelHeight.SelectedIndex = 1;
            else if (Math.Abs(nh - 6.00) < 0.05) cmbModelHeight.SelectedIndex = 2;
            else if (Math.Abs(nh - 4.50) < 0.05) cmbModelHeight.SelectedIndex = 3;
            else if (Math.Abs(nh - 4.00) < 0.05) cmbModelHeight.SelectedIndex = 4;
            else cmbModelHeight.SelectedIndex = 0;
        }

        private FilamentPaletteResult BuildCurrentUIPalette()
        {
            bool isDual = GetSelectedModelHeightMm() > 5.0;
            string dualTextHex = isDualTextCross ? ColorToHex(dualBotColor) : ColorToHex(dualTextColor);
            return BuildFilamentPalette(isDual,
                ColorToHex(flatBgColor), ColorToHex(flatTextColor),
                ColorToHex(dualBotColor), ColorToHex(dualTopColor), dualTextHex);
        }

        private void UpdateColorCountWarning()
        {
            if (lblColorCount == null) return;
            var pal = BuildCurrentUIPalette();
            int n = pal.Colors.Count;
            if (pal.TooManyColors)
            {
                lblColorCount.Text = string.Format("{0} / 4 RENK!", n);
                lblColorCount.ForeColor = Color.FromArgb(185, 28, 28);
                lblColorCount.BackColor = Color.FromArgb(254, 226, 226);
                lblColorCount.Visible = true;
            }
            else
            {
                lblColorCount.Visible = false;
            }
        }

        private bool CheckColorLimitOrWarn()
        {
            var pal = BuildCurrentUIPalette();
            if (!pal.TooManyColors) return true;
            MessageBox.Show(
                string.Format("Snapmaker U1 yazıcı en fazla 4 renk destekler!\nŞu anda {0} farklı renk seçili:\n{1}\n\nLütfen ortak bir renk kullanarak renk sayısını 4 veya altına düşürün.",
                    pal.Colors.Count, string.Join(", ", pal.Colors.ToArray())),
                "Renk Sınırı (En Fazla 4 Renk)", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return false;
        }

        private void UpdateHeightDependentUI()
        {
            double mh = GetSelectedModelHeightMm();
            bool isDual = mh > 5.0;
            bool isSeq = currentMode == GeneratorMode.SiraliKlips;

            if (btnColorDualBot != null) btnColorDualBot.Enabled = isDual;
            if (btnColorDualTop != null) btnColorDualTop.Enabled = isDual;
            if (btnColorDualText != null) { btnColorDualText.Visible = true; btnColorDualText.Enabled = isDual; }
            if (lblDualColors != null) lblDualColors.Text = "Çift: Alt / Üst / Yazı";
            if (pnlDualColorBox != null)
            {
                pnlDualColorBox.Width = 168;
                pnlDualColorBox.Invalidate();
            }
            if (btnSwapColors != null)
            {
                btnSwapColors.Enabled = isDual;
                btnSwapColors.Left = 126;
            }

            if (!isSeq && grpBot != null)
            {
                grpBot.Enabled = isDual;
                grpBot.Text = isDual
                    ? (currentMode == GeneratorMode.MarkaTipi ? "Alt Yazı  ·  Seri No" : "Alt Yazı  ·  Telefon")
                    : "Alt Yazı  ·  (Tek Satırda Devre Dışı)";
            }

            bool heightChanged = Math.Abs(mh - lastSyncedModelHeightMm) > 0.05;
            if (numSeqHeight != null)
            {
                decimal maxH = (decimal)mh;
                numSeqHeight.Maximum = maxH;
                if (heightChanged)
                {
                    decimal idealSeq = (mh >= 8.5) ? 6.50m : ((mh >= 7.5) ? 5.80m : ((mh >= 5.5) ? 4.40m : ((mh >= 4.25) ? 3.30m : 2.90m)));
                    if (idealSeq > maxH) idealSeq = maxH;
                    numSeqHeight.Value = idealSeq;
                }
                else if (numSeqHeight.Value > maxH)
                {
                    numSeqHeight.Value = maxH;
                }
            }
            if (numTextHeightTop != null && numTextHeightBot != null)
            {
                decimal bandMax = (decimal)(isDual ? mh * 0.5 : mh);
                numTextHeightTop.Maximum = bandMax;
                numTextHeightBot.Maximum = bandMax;
                if (heightChanged)
                {
                    decimal idealTop = isDual
                        ? ((mh >= 8.5) ? 3.20m : ((mh >= 7.5) ? 2.85m : 2.15m))
                        : ((mh >= 4.25) ? 3.30m : 2.90m);
                    decimal idealBot = isDual
                        ? ((mh >= 8.5) ? 3.00m : ((mh >= 7.5) ? 2.65m : 2.05m))
                        : idealTop;
                    if (idealTop > bandMax) idealTop = bandMax;
                    if (idealBot > bandMax) idealBot = bandMax;
                    numTextHeightTop.Value = idealTop;
                    numTextHeightBot.Value = idealBot;
                }
                else
                {
                    if (numTextHeightTop.Value > bandMax) numTextHeightTop.Value = bandMax;
                    if (numTextHeightBot.Value > bandMax) numTextHeightBot.Value = bandMax;
                }
            }
            lastSyncedModelHeightMm = mh;

            UpdateSeqTotal();
            UpdateColorCountWarning();
            UpdateFontPreview();
            UpdatePreviewSummary();
        }

        private void UpdatePreviewSummary()
        {
            if (lblPreviewSummary == null) return;
            string mat = cmbMaterial != null && cmbMaterial.SelectedItem != null ? cmbMaterial.SelectedItem.ToString() : "PLA";
            double lh = GetSelectedLayerHeight();
            string spd = (rbSpeedSlow != null && rbSpeedSlow.Checked) ? "Yavaş" : "Hızlı";
            bool isPetg = mat.StartsWith("PETG", StringComparison.OrdinalIgnoreCase);
            bool noBrim = isPetg || (chkNoBrim != null && chkNoBrim.Checked);
            double mh = GetSelectedModelHeightMm();
            string plateTxt = (mh > 5.0) ? "2 Tabla" : "Tek Tabla";
            lblPreviewSummary.Text = string.Format(CultureInfo.InvariantCulture,
                "{0} · {1:0.00} mm · {2} · {3} · {4:0.#} mm ({5})",
                mat, lh, spd, noBrim ? "Brim Kapalı" : "Brim Açık", mh, plateTxt);
        }

        private void ShowAdvancedGeometryDialog()
        {
            using (Form dlg = new Form())
            {
                dlg.Text = "Gelişmiş Geometri & Şablon";
                dlg.ClientSize = new Size(400, 270);
                dlg.FormBorderStyle = FormBorderStyle.FixedDialog;
                dlg.StartPosition = FormStartPosition.CenterParent;
                dlg.MaximizeBox = false;
                dlg.MinimizeBox = false;
                dlg.BackColor = UiCard;
                dlg.Font = UiF(9f);

                UiLabel(dlg, "Kabartma (mm)", 20, 18, 110);
                NumericUpDown nEmb = new NumericUpDown { Location = new Point(20, 38), Size = new Size(110, 26), DecimalPlaces = 2, Increment = 0.05m, Minimum = 0.00m, Maximum = 1.00m, Value = numEmboss.Value };

                UiLabel(dlg, "Gömülme (mm)", 145, 18, 110);
                NumericUpDown nEmbd = new NumericUpDown { Location = new Point(145, 38), Size = new Size(110, 26), DecimalPlaces = 2, Increment = 0.05m, Minimum = 0.30m, Maximum = 1.00m, Value = numEmbed.Value };

                UiLabel(dlg, "Sarkma Pahı (°)", 270, 18, 110);
                NumericUpDown nChm = new NumericUpDown { Location = new Point(270, 38), Size = new Size(110, 26), DecimalPlaces = 0, Increment = 5m, Minimum = 0m, Maximum = 60m, Value = numChamfer.Value };

                UiLabel(dlg, "Şablon Dosyası (.3mf.bak)", 20, 84, 360);
                TextBox txtBak = new TextBox { Location = new Point(20, 104), Size = new Size(272, 24), ReadOnly = true, BackColor = Color.FromArgb(248, 250, 252), Text = selectedBakPath };
                ModernButton btnPickBak = UiButton(dlg, "Gözat", "", ButtonKind.Secondary, 300, 102, 80, 28);
                btnPickBak.Click += (s, e) =>
                {
                    BtnBrowseBak_Click(s, e);
                    txtBak.Text = selectedBakPath;
                };

                ModernButton btnResetGeo = UiButton(dlg, "Varsayılanlar", "", ButtonKind.Ghost, 20, 212, 110, 36);
                btnResetGeo.Click += (s, e) =>
                {
                    nEmb.Value = 0.20m;
                    nEmbd.Value = 0.60m;
                    nChm.Value = 0m;
                    selectedBakPath = GetDefaultBakPath(currentMode == GeneratorMode.MarkaTipi ? "MARKA_TIPI.3mf.bak" : "BOS_KLIPS_9MM.3mf.bak");
                    txtBak.Text = selectedBakPath;
                };

                ModernButton btnSaveGeo = UiButton(dlg, "Uygula", "", ButtonKind.Primary, 200, 212, 90, 36);
                ModernButton btnCancelGeo = UiButton(dlg, "İptal", "", ButtonKind.Secondary, 298, 212, 82, 36);
                btnSaveGeo.Click += (s, e) =>
                {
                    numEmboss.Value = nEmb.Value;
                    numEmbed.Value = nEmbd.Value;
                    numChamfer.Value = nChm.Value;
                    dlg.DialogResult = DialogResult.OK;
                    dlg.Close();
                };
                btnCancelGeo.Click += (s, e) => dlg.Close();

                dlg.Controls.AddRange(new Control[] { nEmb, nEmbd, nChm, txtBak, btnPickBak, btnResetGeo, btnSaveGeo, btnCancelGeo });
                dlg.AcceptButton = btnSaveGeo;
                dlg.CancelButton = btnCancelGeo;
                dlg.ShowDialog(this);
            }
        }

        private void UpdateSeqTotal()
        {
            UpdateSeqPresetButtons();
            bool isDual = GetSelectedModelHeightMm() > 5.0;
            string tablaLbl = isDual ? "2 tabla" : "Tek tabla";
            var custom = ParseSeqCustomLabels();
            if (custom.Count > 0)
            {
                lblSeqTotalCount.Text = string.Format("{0} tekil klips  ·  {1}", custom.Count, tablaLbl);
                UpdateFontPreview();
                return;
            }
            int s = (int)numSeqStart.Value;
            int e = (int)numSeqEnd.Value;
            if (e < s) e = s;
            int count = (e - s + 1) + (chkIncludeGender.Checked ? 2 : 0);
            lblSeqTotalCount.Text = string.Format("Toplam {0} klips  ·  {1}", count, tablaLbl);
            UpdateFontPreview();
            UpdatePreviewSummary();
        }

        public void SetMode(GeneratorMode newMode)
        {
            currentMode = newMode;

            // Üst bardaki mod seçici (segment kontrol)
            ((ModernButton)btnModeIsimli).Active = newMode == GeneratorMode.IsimliKlips;
            ((ModernButton)btnModeSirali).Active = newMode == GeneratorMode.SiraliKlips;
            ((ModernButton)btnModeMarka).Active = newMode == GeneratorMode.MarkaTipi;

            bool isSeq = newMode == GeneratorMode.SiraliKlips;
            grpTop.Visible = !isSeq;
            grpBot.Visible = !isSeq;
            grpSeqNums.Visible = isSeq;
            grpSeqFont.Visible = isSeq;

            if (isSeq)
            {
                lblModeDesc.Text = "Numaralı klips seti (01-50), isteğe bağlı Dişi / Erkek • seçili yüksekliğe göre 1 veya 2 tabla";
                selectedBakPath = GetDefaultBakPath("BOS_KLIPS_9MM.3mf.bak");
            }
            else if (newMode == GeneratorMode.MarkaTipi)
            {
                grpTop.Text = "Üst Yazı  ·  Marka";
                grpBot.Text = "Alt Yazı  ·  Seri No";
                lblModeDesc.Text = "360° kesintisiz yuvarlak halka • dış çap ~11.25 mm, iç çap ~8.60 mm";
                selectedBakPath = GetDefaultBakPath("MARKA_TIPI.3mf.bak");
            }
            else
            {
                grpTop.Text = "Üst Yazı  ·  İsim";
                grpBot.Text = "Alt Yazı  ·  Telefon";
                lblModeDesc.Text = "Kişiye özel klipsli halka • 4/4.5 mm tek renk veya 8/9 mm çift tabla, 258° yazı yayı";
                selectedBakPath = GetDefaultBakPath("BOS_KLIPS_9MM.3mf.bak");
            }
            btnGenerate.Text = GenerateButtonText();

            UpdateHeightDependentUI();
        }

        private void InitFontLists(ComboBox cmbTop, ComboBox cmbBot, ComboBox cmbSeq, TextBox txtSearch, TextBox txtSeqSearch, string defaultTop, string defaultBot)
        {
            FontManager.EnsureInitialized();
            RefreshFontLists(defaultTop, defaultBot);

            txtSearch.TextChanged += (s, e) =>
            {
                string filter = txtSearch.Text.Trim();
                string curTop = cmbTop.SelectedItem != null ? cmbTop.SelectedItem.ToString() : defaultTop;
                string curBot = cmbBot.SelectedItem != null ? cmbBot.SelectedItem.ToString() : defaultBot;
                PopulateFonts(cmbTop, filter, curTop);
                PopulateFonts(cmbBot, filter, curBot);
                UpdateFontPreview();
            };

            if (txtSeqSearch != null)
            {
                txtSeqSearch.TextChanged += (s, e) =>
                {
                    string filter = txtSeqSearch.Text.Trim();
                    string curSeq = cmbSeq.SelectedItem != null ? cmbSeq.SelectedItem.ToString() : "Trebuchet MS";
                    PopulateFonts(cmbSeq, filter, curSeq);
                    UpdateFontPreview();
                };
            }
        }

        private void RefreshFontLists(string preferTop = null, string preferBot = null)
        {
            allSystemFonts.Clear();

            // 1. Önce özel / gömülü fontlar
            foreach (var cf in FontManager.GetCustomFontNames())
            {
                string displayName = cf + " [Özel]";
                if (!allSystemFonts.Contains(displayName)) allSystemFonts.Add(displayName);
            }

            // 2. Popüler 3D baskı fontları
            string[] topFonts = new string[] {
                "Trebuchet MS", "Arial", "Segoe UI", "Tahoma", "Bahnschrift", "Impact", "Verdana", "Consolas"
            };

            foreach (var tf in topFonts)
            {
                try {
                    using (FontFamily ff = new FontFamily(tf)) {
                        if (!allSystemFonts.Contains(tf)) allSystemFonts.Add(tf);
                    }
                } catch {}
            }

            // 3. Windows'un tüm diğer sistem fontları
            foreach (var ff in FontFamily.Families)
            {
                try {
                    if (!allSystemFonts.Contains(ff.Name))
                    {
                        allSystemFonts.Add(ff.Name);
                    }
                } catch {}
            }

            string curTop = preferTop ?? (cmbFontTop != null && cmbFontTop.SelectedItem != null ? cmbFontTop.SelectedItem.ToString() : "Trebuchet MS");
            string curBot = preferBot ?? (cmbFontBot != null && cmbFontBot.SelectedItem != null ? cmbFontBot.SelectedItem.ToString() : "Trebuchet MS");
            string curSeq = (cmbSeqFont != null && cmbSeqFont.SelectedItem != null) ? cmbSeqFont.SelectedItem.ToString() : "Trebuchet MS";
            string filter = txtFontFilter != null ? txtFontFilter.Text.Trim() : "";

            PopulateFonts(cmbFontTop, filter, curTop);
            PopulateFonts(cmbFontBot, filter, curBot);
            if (cmbSeqFont != null) PopulateFonts(cmbSeqFont, "", curSeq);
            UpdateFontPreview();
            UpdatePreviewSummary();
        }

        private void PopulateFonts(ComboBox cmb, string filter, string selectedFont)
        {
            if (cmb == null) return;
            cmb.BeginUpdate();
            cmb.Items.Clear();
            foreach (var fn in allSystemFonts)
            {
                if (string.IsNullOrEmpty(filter) || fn.IndexOf(filter, StringComparison.OrdinalIgnoreCase) >= 0)
                {
                    cmb.Items.Add(fn);
                }
            }

            if (cmb.Items.Count > 0)
            {
                int selIdx = -1;
                if (!string.IsNullOrEmpty(selectedFont))
                {
                    string cleanTarget = FontManager.CleanFontName(selectedFont);
                    for (int i = 0; i < cmb.Items.Count; i++)
                    {
                        string itemStr = cmb.Items[i].ToString();
                        if (itemStr.Equals(selectedFont, StringComparison.OrdinalIgnoreCase) ||
                            FontManager.CleanFontName(itemStr).Equals(cleanTarget, StringComparison.OrdinalIgnoreCase))
                        {
                            selIdx = i;
                            break;
                        }
                    }
                }
                cmb.SelectedIndex = (selIdx >= 0) ? selIdx : 0;
            }
            cmb.EndUpdate();
        }

        private static Font CreateSafeFont(string fontName, float size)
        {
            return FontManager.CreateFont(fontName, size, FontStyle.Bold);
        }

        private void RefreshColorPresetsFromPrinterSlots(bool keepCustomSelection = true)
        {
            if (cmbColorPresets == null) return;
            bool[] checks; Color[] colors; string[] names;
            LoadPrinterSlotsData(out checks, out colors, out names);
            isUpdatingColorPresets = true;
            try
            {
                cmbColorPresets.Items.Clear();
                colorPresetColors.Clear();
                for (int i = 0; i < 4; i++)
                {
                    for (int j = 0; j < 4; j++)
                    {
                        if (i == j) continue;
                        string n1 = string.IsNullOrWhiteSpace(names[i]) ? ("Slot " + (i + 1)) : names[i].Trim();
                        string n2 = string.IsNullOrWhiteSpace(names[j]) ? ("Slot " + (j + 1)) : names[j].Trim();
                        cmbColorPresets.Items.Add(string.Format("{0}-{1} · Çapraz [{2}-{3}]", n1, n2, i + 1, j + 1));
                        colorPresetColors.Add(new Color[] { colors[i], colors[j], colors[i], colors[j], colors[j] });
                    }
                }
                cmbColorPresets.Items.Add("Özel Renk Seç...");
                cmbColorPresets.SelectedIndex = keepCustomSelection ? (cmbColorPresets.Items.Count - 1) : 0;
            }
            finally { isUpdatingColorPresets = false; }
        }

        private void CmbColorPresets_SelectedIndexChanged(object sender, EventArgs e)
        {
            if (isUpdatingColorPresets || cmbColorPresets == null) return;
            int idx = cmbColorPresets.SelectedIndex;
            if (idx >= 0 && idx < colorPresetColors.Count)
            {
                Color[] c = colorPresetColors[idx];
                isDualTextCross = true;
                SetColors(c[0], c[1], c[2], c[3], c[4]);
            }
        }

        private void SetColors(Color flatBg, Color flatText, Color dualBot, Color dualTop, Color dualText, bool updateComboToCustom = false)
        {
            flatBgColor = flatBg;
            flatTextColor = flatText;
            dualBotColor = dualBot;
            dualTopColor = dualTop;
            dualTextColor = dualText;
            if (btnColorFlatBg != null) btnColorFlatBg.BackColor = flatBg;
            if (btnColorFlatText != null) btnColorFlatText.BackColor = flatText;
            if (btnColorDualBot != null) btnColorDualBot.BackColor = dualBot;
            if (btnColorDualTop != null) btnColorDualTop.BackColor = dualTop;
            if (btnColorDualText != null)
            {
                btnColorDualText.Caption = isDualTextCross ? "Ç" : "Y";
                btnColorDualText.BackColor = isDualTextCross ? Color.FromArgb(241, 245, 249) : dualText;
            }
            if (updateComboToCustom && cmbColorPresets != null)
            {
                cmbColorPresets.SelectedIndex = cmbColorPresets.Items.Count - 1;
            }
            UpdateColorCountWarning();
            UpdateFontPreview();
            UpdatePreviewSummary();
        }

        private bool PickColorFromPrinterSlots(Color currentColor, string title, out Color picked, bool allowCross = false, Action onCross = null)
        {
            picked = currentColor;
            bool[] checks;
            Color[] slotCols;
            string[] slotNames;
            LoadPrinterSlotsData(out checks, out slotCols, out slotNames);

            using (Form dlg = new Form())
            {
                dlg.Text = title;
                dlg.ClientSize = new Size(allowCross ? 419 : 340, 178);
                dlg.FormBorderStyle = FormBorderStyle.FixedDialog;
                dlg.StartPosition = FormStartPosition.CenterParent;
                dlg.MaximizeBox = false;
                dlg.MinimizeBox = false;
                dlg.BackColor = UiCard;
                dlg.Font = UiF(9f);

                Label lbl = new Label
                {
                    Text = "Yazıcı Slotları (E1–E4) — Takılı renklerden seçin:",
                    Location = new Point(16, 14),
                    Size = new Size(dlg.ClientSize.Width - 32, 20),
                    Font = UiF(8.75f, true),
                    ForeColor = UiTextSoft
                };
                dlg.Controls.Add(lbl);

                Color resultColor = currentColor;
                bool ok = false;
                string curHex = ColorToHex(currentColor);

                for (int i = 0; i < 4; i++)
                {
                    int idx = i;
                    int x = 16 + i * 79;
                    Color sc = slotCols[i];
                    bool isCur = !(allowCross && isDualTextCross) && string.Equals(ColorToHex(sc), curHex, StringComparison.OrdinalIgnoreCase);

                    Panel card = new Panel
                    {
                        Location = new Point(x, 42),
                        Size = new Size(71, 74),
                        BackColor = isCur ? UiAccentSoft : Color.FromArgb(248, 250, 252),
                        Cursor = Cursors.Hand
                    };
                    card.Paint += (s, e) =>
                    {
                        e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
                        using (Pen p = new Pen(isCur ? UiAccent : UiField, isCur ? 2f : 1f))
                            e.Graphics.DrawRectangle(p, 0, 0, card.Width - 1, card.Height - 1);
                        using (Brush b = new SolidBrush(sc))
                            e.Graphics.FillRectangle(b, 12, 8, 47, 30);
                        using (Pen bp = new Pen(Color.FromArgb(140, 100, 116, 139), 1f))
                            e.Graphics.DrawRectangle(bp, 12, 8, 47, 30);
                        string cap = string.Format("E{0}", idx + 1);
                        Color fg = (RelLuminance(sc) > 0.45) ? Color.FromArgb(15, 23, 42) : Color.White;
                        TextRenderer.DrawText(e.Graphics, cap, UiF(8.5f, true), new Rectangle(12, 8, 47, 30), fg,
                            TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix);
                        string nm = string.IsNullOrEmpty(slotNames[idx]) ? ColorToHex(sc) : slotNames[idx];
                        TextRenderer.DrawText(e.Graphics, nm, UiF(8f, isCur), new Rectangle(3, 43, card.Width - 6, 26), UiText,
                            TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix);
                    };
                    card.Click += (s, e) =>
                    {
                        resultColor = sc;
                        ok = true;
                        dlg.DialogResult = DialogResult.OK;
                        dlg.Close();
                    };
                    dlg.Controls.Add(card);
                }

                if (allowCross)
                {
                    int cx = 16 + 4 * 79;
                    Panel crossCard = new Panel
                    {
                        Location = new Point(cx, 42),
                        Size = new Size(71, 74),
                        BackColor = isDualTextCross ? UiAccentSoft : Color.FromArgb(248, 250, 252),
                        Cursor = Cursors.Hand
                    };
                    crossCard.Paint += (s, e) =>
                    {
                        e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
                        using (Pen p = new Pen(isDualTextCross ? UiAccent : UiField, isDualTextCross ? 2f : 1f))
                            e.Graphics.DrawRectangle(p, 0, 0, crossCard.Width - 1, crossCard.Height - 1);
                        using (Brush b1 = new SolidBrush(dualTopColor)) e.Graphics.FillRectangle(b1, 12, 8, 24, 30);
                        using (Brush b2 = new SolidBrush(dualBotColor)) e.Graphics.FillRectangle(b2, 36, 8, 23, 30);
                        using (Pen bp = new Pen(Color.FromArgb(140, 100, 116, 139), 1f)) e.Graphics.DrawRectangle(bp, 12, 8, 47, 30);
                        TextRenderer.DrawText(e.Graphics, "Çapraz", UiF(8f, isDualTextCross), new Rectangle(3, 43, crossCard.Width - 6, 26), UiText,
                            TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix);
                    };
                    crossCard.Click += (s, e) =>
                    {
                        if (onCross != null) onCross();
                        dlg.DialogResult = DialogResult.Cancel;
                        dlg.Close();
                    };
                    dlg.Controls.Add(crossCard);
                }

                ModernButton btnCustom = UiButton(dlg, "Özel Renk Seç...", "", ButtonKind.Secondary, 16, 130, 132, 32);
                btnCustom.Font = UiF(8.5f);
                btnCustom.Click += (s, e) =>
                {
                    using (ColorDialog cd = new ColorDialog { Color = currentColor, FullOpen = true })
                    {
                        if (cd.ShowDialog(dlg) == DialogResult.OK)
                        {
                            resultColor = cd.Color;
                            ok = true;
                            dlg.DialogResult = DialogResult.OK;
                            dlg.Close();
                        }
                    }
                };

                ModernButton btnCancel = UiButton(dlg, "İptal", "", ButtonKind.Ghost, dlg.ClientSize.Width - 96, 130, 80, 32);
                btnCancel.Click += (s, e) => dlg.Close();
                dlg.CancelButton = btnCancel;

                dlg.ShowDialog(this);
                if (ok) { picked = resultColor; return true; }
                return false;
            }
        }

        private void BtnColorFlatBg_Click(object sender, EventArgs e)
        {
            Color c;
            if (PickColorFromPrinterSlots(flatBgColor, "Düz Klips Zemin Rengi", out c))
                SetColors(c, flatTextColor, dualBotColor, dualTopColor, dualTextColor, true);
        }

        private void BtnColorFlatText_Click(object sender, EventArgs e)
        {
            Color c;
            if (PickColorFromPrinterSlots(flatTextColor, "Düz Klips Yazı Rengi", out c))
                SetColors(flatBgColor, c, dualBotColor, dualTopColor, dualTextColor, true);
        }

        private void BtnColorDualBot_Click(object sender, EventArgs e)
        {
            Color c;
            if (PickColorFromPrinterSlots(dualBotColor, "Çift Renk Alt Şerit Rengi", out c))
                SetColors(flatBgColor, flatTextColor, c, dualTopColor, dualTextColor, true);
        }

        private void BtnColorDualTop_Click(object sender, EventArgs e)
        {
            Color c;
            if (PickColorFromPrinterSlots(dualTopColor, "Çift Renk Üst Şerit Rengi", out c))
                SetColors(flatBgColor, flatTextColor, dualBotColor, c, dualTextColor, true);
        }

        private void BtnColorDualText_Click(object sender, EventArgs e)
        {
            Color c;
            if (PickColorFromPrinterSlots(dualTextColor, "Çift Renkli Klips Yazı Rengi", out c, currentMode != GeneratorMode.SiraliKlips, () =>
            {
                isDualTextCross = true;
                if (btnColorDualText != null) { btnColorDualText.Caption = "Ç"; btnColorDualText.BackColor = Color.FromArgb(241, 245, 249); btnColorDualText.Invalidate(); }
                UpdateColorCountWarning();
                UpdateFontPreview();
            }))
            {
                isDualTextCross = false;
                if (btnColorDualText != null) btnColorDualText.Caption = "Y";
                SetColors(flatBgColor, flatTextColor, dualBotColor, dualTopColor, c, true);
            }
        }

        private void BtnSwapColors_Click(object sender, EventArgs e)
        {
            SetColors(flatBgColor, flatTextColor, dualTopColor, dualBotColor, dualTextColor, true);
        }

        private static string ColorToHex(Color c)
        {
            return string.Format("#{0:X2}{1:X2}{2:X2}", c.R, c.G, c.B);
        }

        private void PnlFontPreview_Paint(object sender, PaintEventArgs e)
        {
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.AntiAliasGridFit;

            int w = pnlFontPreview.ClientSize.Width;
            int h = pnlFontPreview.ClientSize.Height;
            g.Clear(UiCard);
            GraphicsPath previewClip = UiRound(new RectangleF(0, 0, w, h), 10f);
            g.SetClip(previewClip);

            double modelH = GetSelectedModelHeightMm();
            bool isDualPlate = modelH > 5.0;
            int plateGap = 10;
            int stripeGap = 2; // Çift renk şeritleri arasındaki ince görsel ayrım

            double safeSpanMm = (currentMode == GeneratorMode.MarkaTipi)
                ? (5.625 * (310.0 * Math.PI / 180.0))
                : (6.0369 * (275.0 * Math.PI / 180.0));

            Rectangle t1Rect, t2Rect;
            int dualBandPx = 0;
            if (isDualPlate)
            {
                // Her iki tablada tüm şerit yükseklikleri birebir eşit (bandPx) olsun ki taşma ve harf boyu iki tablada %100 aynı görünsün
                dualBandPx = Math.Max(24, (h - plateGap - stripeGap) / 4);
                int t1H = 2 * dualBandPx;
                int t2H = 2 * dualBandPx + stripeGap;
                int startY = Math.Max(0, (h - (t1H + plateGap + t2H)) / 2);
                t1Rect = new Rectangle(0, startY, w, t1H);
                t2Rect = new Rectangle(0, startY + t1H + plateGap, w, t2H);
            }
            else
            {
                double pxPerMm = (w - 16.0) / safeSpanMm;
                int singleH = Math.Min(h - 12, Math.Max(56, (int)Math.Round(modelH * pxPerMm * 1.25)));
                int topY = Math.Max(0, (h - singleH) / 2);
                t1Rect = new Rectangle(0, topY, w, singleH);
                t2Rect = Rectangle.Empty;
            }

            if (currentMode == GeneratorMode.SiraliKlips)
            {
                string seqFont = cmbSeqFont != null && cmbSeqFont.SelectedItem != null ? cmbSeqFont.SelectedItem.ToString() : "Trebuchet MS";
                double seqH = numSeqHeight != null ? (double)numSeqHeight.Value : 3.80;
                double seqStr = numSeqStretch != null ? (double)numSeqStretch.Value / 100.0 : 1.0;
                double seqG = numSeqGap != null ? (double)numSeqGap.Value : 0.00;
                double seqW = numSeqWidth != null ? (double)numSeqWidth.Value : 0.00;
                bool autoSpread = (chkAutoSpreadSeq != null && chkAutoSpreadSeq.Checked);
                var _prevCust = ParseSeqCustomLabels();
                string sampleNum = _prevCust.Count > 0 ? _prevCust[0] : (numSeqStart != null ? ((int)numSeqStart.Value).ToString("D2") : "01");
                string stretchBadge = Math.Abs(seqStr - 1.0) > 0.01 ? string.Format("  ·  %{0:0}", seqStr * 100.0) : "";

                float seqSafePx = (float)(safeSpanMm * (t1Rect.Height / modelH));
                int seqSafeLeft = Math.Max(8, (int)Math.Round((w - seqSafePx) * 0.5));
                int seqSafeRight = Math.Min(w - 8, (int)Math.Round((w + seqSafePx) * 0.5));

                using (Brush lockShade = new SolidBrush(Color.FromArgb(52, 15, 23, 42)))
                using (Pen borderPen = new Pen(Color.FromArgb(100, 15, 23, 42), 1))
                using (Pen lockPenDark = new Pen(Color.FromArgb(150, 15, 23, 42), 1) { DashStyle = DashStyle.Dash })
                using (Pen lockPenLight = new Pen(Color.FromArgb(150, 255, 255, 255), 1) { DashStyle = DashStyle.Dot })
                {
                    // Tabla 1: Düz gövde (sıfır boşluk)
                    using (Brush bg = new SolidBrush(flatBgColor))
                    using (Brush txt = new SolidBrush(flatTextColor))
                    {
                        g.FillRectangle(bg, t1Rect);
                        if (seqSafeLeft > 2) g.FillRectangle(lockShade, t1Rect.Left, t1Rect.Top, seqSafeLeft - t1Rect.Left, t1Rect.Height);
                        if (seqSafeRight < t1Rect.Right - 2) g.FillRectangle(lockShade, seqSafeRight, t1Rect.Top, t1Rect.Right - seqSafeRight, t1Rect.Height);
                        g.DrawRectangle(borderPen, t1Rect.X, t1Rect.Y, t1Rect.Width - 1, t1Rect.Height - 1);
                        g.DrawLine(lockPenDark, seqSafeLeft, t1Rect.Top + 1, seqSafeLeft, t1Rect.Bottom - 1);
                        g.DrawLine(lockPenLight, seqSafeLeft + 1, t1Rect.Top + 1, seqSafeLeft + 1, t1Rect.Bottom - 1);
                        g.DrawLine(lockPenDark, seqSafeRight, t1Rect.Top + 1, seqSafeRight, t1Rect.Bottom - 1);
                        g.DrawLine(lockPenLight, seqSafeRight - 1, t1Rect.Top + 1, seqSafeRight - 1, t1Rect.Bottom - 1);
                        DrawScaledProportionalText(g, sampleNum, seqFont, txt, t1Rect, seqH, modelH, seqW, seqG, seqStr, true, safeSpanMm, autoSpread);
                        DrawBadge(g, (isDualPlate ? "TABLA 1  ·  DÜZ" : string.Format(CultureInfo.InvariantCulture, "TEK TABLA  ·  {0:0.##} mm", modelH)) + stretchBadge, t1Rect.X + 6, t1Rect.Y + 5, flatTextColor);
                        if (!isDualPlate) DrawBadge(g, "KİLİT", 6, t1Rect.Bottom - 20, Color.White);
                    }

                    // Tabla 2: Çift Şerit (Üst/Alt şerit arasında stripeGap boşluğu; yazı kutusu t1Rect yüksekliğiyle eş)
                    if (isDualPlate)
                    {
                        Rectangle t2UpperRect = new Rectangle(t2Rect.X, t2Rect.Y, t2Rect.Width, dualBandPx);
                        Rectangle t2LowerRect = new Rectangle(t2Rect.X, t2Rect.Y + dualBandPx + stripeGap, t2Rect.Width, dualBandPx);
                        Rectangle t2TextRect = new Rectangle(t2Rect.X, t2Rect.Y + stripeGap / 2, t2Rect.Width, t1Rect.Height);
                        using (Brush bgUpper = new SolidBrush(dualTopColor))
                        using (Brush bgLower = new SolidBrush(dualBotColor))
                        using (Brush txt = new SolidBrush(dualTextColor))
                        {
                            g.FillRectangle(bgUpper, t2UpperRect);
                            g.FillRectangle(bgLower, t2LowerRect);
                            if (seqSafeLeft > 2)
                            {
                                g.FillRectangle(lockShade, t2UpperRect.Left, t2UpperRect.Top, seqSafeLeft - t2UpperRect.Left, t2UpperRect.Height);
                                g.FillRectangle(lockShade, t2LowerRect.Left, t2LowerRect.Top, seqSafeLeft - t2LowerRect.Left, t2LowerRect.Height);
                            }
                            if (seqSafeRight < t2Rect.Right - 2)
                            {
                                g.FillRectangle(lockShade, seqSafeRight, t2UpperRect.Top, t2UpperRect.Right - seqSafeRight, t2UpperRect.Height);
                                g.FillRectangle(lockShade, seqSafeRight, t2LowerRect.Top, t2LowerRect.Right - seqSafeRight, t2LowerRect.Height);
                            }
                            g.DrawRectangle(borderPen, t2UpperRect.X, t2UpperRect.Y, t2UpperRect.Width - 1, t2UpperRect.Height - 1);
                            g.DrawRectangle(borderPen, t2LowerRect.X, t2LowerRect.Y, t2LowerRect.Width - 1, t2LowerRect.Height - 1);
                            g.DrawLine(lockPenDark, seqSafeLeft, t2Rect.Top + 1, seqSafeLeft, t2Rect.Bottom - 1);
                            g.DrawLine(lockPenLight, seqSafeLeft + 1, t2Rect.Top + 1, seqSafeLeft + 1, t2Rect.Bottom - 1);
                            g.DrawLine(lockPenDark, seqSafeRight, t2Rect.Top + 1, seqSafeRight, t2Rect.Bottom - 1);
                            g.DrawLine(lockPenLight, seqSafeRight - 1, t2Rect.Top + 1, seqSafeRight - 1, t2Rect.Bottom - 1);

                            DrawScaledProportionalText(g, sampleNum, seqFont, txt, t2TextRect, seqH, modelH, seqW, seqG, seqStr, true, safeSpanMm, autoSpread);
                            DrawBadge(g, "TABLA 2  ·  ÇİFT ŞERİT" + stretchBadge, t2Rect.X + 6, t2Rect.Y + 5, dualTextColor);
                            DrawBadge(g, "KİLİT", 6, t2Rect.Bottom - 20, Color.White);
                        }
                    }
                }
            }
            else
            {
                string topStr = txtTopText.Text ?? "";
                string botStr = txtBotText.Text ?? "";
                bool useSoftG = (chkSoftG != null && chkSoftG.Checked);
                topStr = ProcessTextWithSoftG(topStr, useSoftG);
                botStr = ProcessTextWithSoftG(botStr, useSoftG);

                string fontTop = cmbFontTop != null && cmbFontTop.SelectedItem != null ? cmbFontTop.SelectedItem.ToString() : "Trebuchet MS";
                string fontBot = cmbFontBot != null && cmbFontBot.SelectedItem != null ? cmbFontBot.SelectedItem.ToString() : "Trebuchet MS";
                double textHeightTop = numTextHeightTop != null ? (double)numTextHeightTop.Value : 3.40;
                double textHeightBot = numTextHeightBot != null ? (double)numTextHeightBot.Value : 3.40;
                double boldnessTop = numWidthScaleTop != null ? (double)numWidthScaleTop.Value : 0.00;
                double boldnessBot = numWidthScaleBot != null ? (double)numWidthScaleBot.Value : 0.00;
                double gapTop = numCharGapTop != null ? (double)numCharGapTop.Value : 0.00;
                double gapBot = numCharGapBot != null ? (double)numCharGapBot.Value : 0.00;
                double stretchTop = numStretchTop != null ? (double)numStretchTop.Value / 100.0 : 1.0;
                double stretchBot = numStretchBot != null ? (double)numStretchBot.Value / 100.0 : 1.0;
                bool autoSpreadTop = (chkAutoSpreadTop != null && chkAutoSpreadTop.Checked);
                bool autoSpreadBot = (chkAutoSpreadBot != null && chkAutoSpreadBot.Checked);
                double bandMm = isDualPlate ? (modelH * 0.5) : modelH;

                double refBandPx = isDualPlate ? (double)dualBandPx : (double)t1Rect.Height;
                float safeSpanPx = (float)(safeSpanMm * (refBandPx / bandMm));
                int safeLeft = Math.Max(8, (int)Math.Round((w - safeSpanPx) * 0.5));
                int safeRight = Math.Min(w - 8, (int)Math.Round((w + safeSpanPx) * 0.5));

                using (Brush lockShade = new SolidBrush(Color.FromArgb(40, 15, 23, 42)))
                using (Pen borderPen = new Pen(Color.FromArgb(100, 15, 23, 42), 1))
                using (Pen safePenDark = new Pen(Color.FromArgb(135, 15, 23, 42), 1) { DashStyle = DashStyle.Dash })
                using (Pen safePenLight = new Pen(Color.FromArgb(135, 255, 255, 255), 1) { DashStyle = DashStyle.Dot })
                {
                    if (!isDualPlate)
                    {
                        using (Brush bg = new SolidBrush(flatBgColor))
                        using (Brush txt = new SolidBrush(flatTextColor))
                        {
                            g.FillRectangle(bg, t1Rect);
                            if (safeLeft > 10) g.FillRectangle(lockShade, t1Rect.Left, t1Rect.Top, safeLeft - t1Rect.Left, t1Rect.Height);
                            if (safeRight < t1Rect.Right - 10) g.FillRectangle(lockShade, safeRight, t1Rect.Top, t1Rect.Right - safeRight, t1Rect.Height);
                            g.DrawRectangle(borderPen, t1Rect.X, t1Rect.Y, t1Rect.Width - 1, t1Rect.Height - 1);
                            if (safeLeft > 10 && safeRight < t1Rect.Right - 10)
                            {
                                g.DrawLine(safePenDark, safeLeft, t1Rect.Top + 1, safeLeft, t1Rect.Bottom - 1);
                                g.DrawLine(safePenLight, safeLeft + 1, t1Rect.Top + 1, safeLeft + 1, t1Rect.Bottom - 1);
                                g.DrawLine(safePenDark, safeRight, t1Rect.Top + 1, safeRight, t1Rect.Bottom - 1);
                                g.DrawLine(safePenLight, safeRight - 1, t1Rect.Top + 1, safeRight - 1, t1Rect.Bottom - 1);
                            }
                            string strTop = Math.Abs(stretchTop - 1.0) > 0.01 ? string.Format("  ·  %{0:0}", stretchTop * 100.0) : "";
                            DrawScaledProportionalText(g, topStr, fontTop, txt, t1Rect, textHeightTop, bandMm, boldnessTop, gapTop, stretchTop, useSoftG, safeSpanMm, autoSpreadTop);
                            DrawBadge(g, string.Format(CultureInfo.InvariantCulture, "TEK TABLA  ·  {0:0.##} mm", modelH) + strTop, t1Rect.X + 6, t1Rect.Y + 4, flatTextColor);
                        }
                    }
                    else
                    {
                        // TABLA 1: Düz gövde (üst + alt bant sıfır boşluk, her iki şerit dualBandPx)
                        Rectangle t1Top = new Rectangle(t1Rect.X, t1Rect.Y, t1Rect.Width, dualBandPx);
                        Rectangle t1Bot = new Rectangle(t1Rect.X, t1Rect.Y + dualBandPx, t1Rect.Width, dualBandPx);
                        using (Brush bg = new SolidBrush(flatBgColor))
                        using (Brush txt = new SolidBrush(flatTextColor))
                        {
                            g.FillRectangle(bg, t1Rect);
                            if (safeLeft > 10) g.FillRectangle(lockShade, t1Rect.Left, t1Rect.Top, safeLeft - t1Rect.Left, t1Rect.Height);
                            if (safeRight < t1Rect.Right - 10) g.FillRectangle(lockShade, safeRight, t1Rect.Top, t1Rect.Right - safeRight, t1Rect.Height);
                            g.DrawRectangle(borderPen, t1Rect.X, t1Rect.Y, t1Rect.Width - 1, t1Rect.Height - 1);
                            if (safeLeft > 10 && safeRight < t1Rect.Right - 10)
                            {
                                g.DrawLine(safePenDark, safeLeft, t1Rect.Top + 1, safeLeft, t1Rect.Bottom - 1);
                                g.DrawLine(safePenLight, safeLeft + 1, t1Rect.Top + 1, safeLeft + 1, t1Rect.Bottom - 1);
                                g.DrawLine(safePenDark, safeRight, t1Rect.Top + 1, safeRight, t1Rect.Bottom - 1);
                                g.DrawLine(safePenLight, safeRight - 1, t1Rect.Top + 1, safeRight - 1, t1Rect.Bottom - 1);
                            }
                            DrawScaledProportionalText(g, topStr, fontTop, txt, t1Top, textHeightTop, bandMm, boldnessTop, gapTop, stretchTop, useSoftG, safeSpanMm, autoSpreadTop);
                            DrawScaledProportionalText(g, botStr, fontBot, txt, t1Bot, textHeightBot, bandMm, boldnessBot, gapBot, stretchBot, useSoftG, safeSpanMm, autoSpreadBot);
                            DrawBadge(g, "TABLA 1  ·  DÜZ", t1Rect.X + 6, t1Rect.Y + 4, flatTextColor);
                        }

                        // TABLA 2: Çift Şerit (Üst şeritte alt şerit renginde yazı, Alt şeritte üst şerit renginde yazı)
                        Rectangle t2Upper = new Rectangle(t2Rect.X, t2Rect.Y, t2Rect.Width, dualBandPx);
                        Rectangle t2Lower = new Rectangle(t2Rect.X, t2Rect.Y + dualBandPx + stripeGap, t2Rect.Width, dualBandPx);
                        using (Brush bgUpper = new SolidBrush(dualTopColor))
                        using (Brush bgLower = new SolidBrush(dualBotColor))
                        using (Brush txtUpper = new SolidBrush(isDualTextCross ? dualBotColor : dualTextColor))
                        using (Brush txtLower = new SolidBrush(isDualTextCross ? dualTopColor : dualTextColor))
                        {
                            g.FillRectangle(bgUpper, t2Upper);
                            g.FillRectangle(bgLower, t2Lower);
                            if (safeLeft > 10)
                            {
                                g.FillRectangle(lockShade, t2Upper.Left, t2Upper.Top, safeLeft - t2Upper.Left, t2Upper.Height);
                                g.FillRectangle(lockShade, t2Lower.Left, t2Lower.Top, safeLeft - t2Lower.Left, t2Lower.Height);
                            }
                            if (safeRight < t2Rect.Right - 10)
                            {
                                g.FillRectangle(lockShade, safeRight, t2Upper.Top, t2Upper.Right - safeRight, t2Upper.Height);
                                g.FillRectangle(lockShade, safeRight, t2Lower.Top, t2Lower.Right - safeRight, t2Lower.Height);
                            }
                            g.DrawRectangle(borderPen, t2Upper.X, t2Upper.Y, t2Upper.Width - 1, t2Upper.Height - 1);
                            g.DrawRectangle(borderPen, t2Lower.X, t2Lower.Y, t2Lower.Width - 1, t2Lower.Height - 1);
                            if (safeLeft > 10 && safeRight < t2Rect.Right - 10)
                            {
                                g.DrawLine(safePenDark, safeLeft, t2Rect.Top + 1, safeLeft, t2Rect.Bottom - 1);
                                g.DrawLine(safePenLight, safeLeft + 1, t2Rect.Top + 1, safeLeft + 1, t2Rect.Bottom - 1);
                                g.DrawLine(safePenDark, safeRight, t2Rect.Top + 1, safeRight, t2Rect.Bottom - 1);
                                g.DrawLine(safePenLight, safeRight - 1, t2Rect.Top + 1, safeRight - 1, t2Rect.Bottom - 1);
                            }
                            DrawScaledProportionalText(g, topStr, fontTop, txtUpper, t2Upper, textHeightTop, bandMm, boldnessTop, gapTop, stretchTop, useSoftG, safeSpanMm, autoSpreadTop);
                            DrawScaledProportionalText(g, botStr, fontBot, txtLower, t2Lower, textHeightBot, bandMm, boldnessBot, gapBot, stretchBot, useSoftG, safeSpanMm, autoSpreadBot);
                            DrawBadge(g, "TABLA 2  ·  ÇİFT ŞERİT", t2Upper.X + 6, t2Upper.Y + 4, isDualTextCross ? dualBotColor : dualTextColor);
                        }
                    }
                }
            }
        }

        private void DrawBadge(Graphics g, string label, float x, float y, Color fg)
        {
            // Küçük, okunaklı etiket: yarı saydam koyu zemin üzerinde beyaz yazı (her renkte okunur)
            using (Font badgeFont = new Font("Segoe UI", 7f, FontStyle.Bold))
            {
                SizeF sz = g.MeasureString(label, badgeFont);
                RectangleF r = new RectangleF(x + 2, y + 2, sz.Width + 10, sz.Height + 3);
                using (GraphicsPath bp = UiRound(r, r.Height / 2f))
                using (Brush bg = new SolidBrush(Color.FromArgb(140, 15, 23, 42)))
                    g.FillPath(bg, bp);
                g.DrawString(label, badgeFont, Brushes.White, new PointF(r.X + 5, r.Y + 1.5f));
            }
        }

        private void DrawScaledProportionalText(Graphics g, string text, string fontName, Brush brush, Rectangle rect, double textHeightMm, double bandHeightMm, double boldnessMm = 0.0, double charGapMm = 0.0, double verticalStretch = 1.0, bool useTurkishFix = false, double safeSpanMm = 28.9715, bool autoSpread = false)
        {
            if (string.IsNullOrEmpty(text)) return;

            float stretchY = (float)verticalStretch;
            if (stretchY <= 0.1f) stretchY = 1.0f;

            float pxPerMm = (float)rect.Height / (float)bandHeightMm;
            float targetHeightPx = (float)(textHeightMm * pxPerMm);
            if (targetHeightPx < 4f) targetHeightPx = 4f;

            float extraGapPx = (float)(charGapMm * pxPerMm);
            float boldnessPx = (float)(boldnessMm * pxPerMm);
            if (boldnessPx < 0f) boldnessPx = 0f;

            FontStyle style = FontStyle.Bold;
            FontFamily ff = FontManager.GetFontFamily(fontName);
            if (!ff.IsStyleAvailable(FontStyle.Bold)) style = FontStyle.Regular;

            float refEmSize = 100f;
            float capHeightAtRef = 70f;
            try
            {
                using (GraphicsPath gp = new GraphicsPath())
                {
                    gp.AddString("H", ff, (int)style, refEmSize, new PointF(0, 0), StringFormat.GenericTypographic);
                    RectangleF b = gp.GetBounds();
                    if (b.Height > 10f) capHeightAtRef = b.Height;
                }
            }
            catch { }

            float emSize = refEmSize * (targetHeightPx / capHeightAtRef);

            using (Font finalFont = FontManager.CreateFont(fontName, emSize, style, GraphicsUnit.Pixel))
            {
                List<RectangleF> naturalBounds = GetNaturalCharBounds(g, text, finalFont, StringFormat.GenericTypographic);

                List<char> chars = new List<char>();
                List<GraphicsPath> charPaths = new List<GraphicsPath>();
                List<float> charOriginsX = new List<float>();

                float minLeftPx = float.MaxValue;
                float maxRightPx = float.MinValue;
                float textMinY = float.MaxValue;
                float textMaxY = float.MinValue;
                int gIdx = 0;
                float clearancePx = (float)((0.25 + Math.Min(0.0, charGapMm)) * pxPerMm);
                float prevRightPx = float.MinValue;

                for (int i = 0; i < text.Length; i++)
                {
                    char c = text[i];
                    if (c == ' ') continue;
                    if (i >= naturalBounds.Count) break;

                    RectangleF nb = naturalBounds[i];

                    GraphicsPath gpChar = CreateCharPath(c, ff, (int)style, emSize, StringFormat.GenericTypographic, useTurkishFix);
                    RectangleF b = gpChar.GetBounds();

                    float originX = nb.X + (gIdx * extraGapPx);
                    if (gIdx > 0 && prevRightPx > float.MinValue)
                    {
                        float reqOriginX = prevRightPx + clearancePx - (b.Left - boldnessPx);
                        if (originX < reqOriginX) originX = reqOriginX;
                    }
                    prevRightPx = originX + b.Right + boldnessPx;
                    chars.Add(c);
                    charPaths.Add(gpChar);
                    charOriginsX.Add(originX);

                    float cLeft = originX + b.Left;
                    float cRight = originX + b.Right + (boldnessPx * 2.0f);
                    if (cLeft < minLeftPx) minLeftPx = cLeft;
                    if (cRight > maxRightPx) maxRightPx = cRight;

                    if (b.Top < textMinY) textMinY = b.Top;
                    if (b.Bottom > textMaxY) textMaxY = b.Bottom;

                    gIdx++;
                }

                if (chars.Count == 0) return;

                // Üreticiyle aynı kural: aksanlar banda sığmıyorsa yalnızca aksanları basıklaştır,
                // yine sığmıyorsa tüm yazıyı dikeyde küçült.
                // Önizlemede otomatik küçültme/sıkıştırma yapma: kullanıcı gerçek boyutu ve taşmayı görsün!
                double allowedMm = ComputeSafeMaxTextMm(bandHeightMm);
                double embossMm = numEmboss != null ? (double)numEmboss.Value : 0.0;
                double chamferDeg = numChamfer != null ? (double)numChamfer.Value : 0.0;
                double chamferMm = (chamferDeg > 0.0 && chamferDeg < 89.0 && embossMm > 1e-4) ? embossMm / Math.Tan(chamferDeg * Math.PI / 180.0) : 0.0;
                double totalReqVMm = ((textMaxY - textMinY + 2f * boldnessPx) * stretchY) / pxPerMm + chamferMm;

                float totalW = maxRightPx - minLeftPx;
                float textCenterY = (textMinY + textMaxY) * 0.5f;

                // Kısa yazılarda yalnızca "Kısa yazıyı yaya yay" tiki açıksa otomatik harf aralığı yayma uygula
                float availW = Math.Min(rect.Width - 16f, (float)(safeSpanMm * pxPerMm));
                if (autoSpread && totalW < availW && totalW > 0f && charOriginsX.Count > 1 && charGapMm >= 0.0 && charGapMm <= 0.05)
                {
                    float remainingPx = availW - totalW;
                    float extraPerGapPx = remainingPx / (charOriginsX.Count - 1);
                    float maxAutoGapPx = (float)(((charOriginsX.Count >= 4) ? 2.60 : 1.50) * pxPerMm);
                    if (extraPerGapPx > maxAutoGapPx) extraPerGapPx = maxAutoGapPx;
                    if (extraPerGapPx > 0.05f * pxPerMm)
                    {
                        float newMinLeft = float.MaxValue;
                        float newMaxRight = float.MinValue;
                        for (int k = 0; k < charOriginsX.Count; k++)
                        {
                            if (k > 0) charOriginsX[k] += k * extraPerGapPx;
                            RectangleF b = charPaths[k].GetBounds();
                            float cLeft = charOriginsX[k] + b.Left;
                            float cRight = charOriginsX[k] + b.Right + (boldnessPx * 2.0f);
                            if (cLeft < newMinLeft) newMinLeft = cLeft;
                            if (cRight > newMaxRight) newMaxRight = cRight;
                        }
                        minLeftPx = newMinLeft;
                        maxRightPx = newMaxRight;
                        totalW = maxRightPx - minLeftPx;
                    }
                }

                // Önizlemede yatay sıkıştırma yok (fitX = 1.0f); taşma varsa kırmızı uyarı rozeti gösterilir
                double totalReqWMm = totalW / pxPerMm;
                bool overH = totalReqVMm > allowedMm + 0.02;
                bool overW = totalReqWMm > safeSpanMm + 0.05;
                float fitX = 1.0f;
                float midX = rect.X + rect.Width / 2f;
                float textMidLocal = minLeftPx + totalW / 2f;
                float cy = rect.Y + rect.Height / 2f;

                GraphicsState clipState = g.Save();
                g.SetClip(rect, CombineMode.Intersect);

                try
                {
                    for (int i = 0; i < chars.Count; i++)
                    {
                        char c = chars[i];
                        GraphicsPath gp = charPaths[i];
                        float originX = charOriginsX[i];

                        if (gp != null)
                        {
                            GraphicsState gState = g.Save();
                            try
                            {
                                g.TranslateTransform(midX + (originX - textMidLocal) * fitX, cy);
                                if (Math.Abs(stretchY - 1.0f) > 0.001f || fitX < 0.999f)
                                {
                                    g.ScaleTransform(fitX, stretchY);
                                }
                                g.TranslateTransform(0, -textCenterY);

                                g.FillPath(brush, gp);

                                if (boldnessPx > 0.05f)
                                {
                                    using (Pen pen = new Pen(brush, boldnessPx * 2.0f))
                                    {
                                        pen.LineJoin = LineJoin.Round;
                                        g.DrawPath(pen, gp);
                                    }
                                }
                            }
                            finally
                            {
                                g.Restore(gState);
                                gp.Dispose();
                            }
                        }
                    }
                }
                finally
                {
                    g.Restore(clipState);
                }

                if (overH || overW)
                {
                    using (Pen warnPen = new Pen(Color.FromArgb(220, 220, 38, 38), 2f))
                        g.DrawRectangle(warnPen, rect.X + 1, rect.Y + 1, rect.Width - 3, rect.Height - 3);

                    string warnTxt = "TAŞTI:";
                    if (overW) warnTxt += string.Format(CultureInfo.InvariantCulture, " Yatay {0:F1}/{1:F1}mm", totalReqWMm, safeSpanMm);
                    if (overH) warnTxt += string.Format(CultureInfo.InvariantCulture, " Dikey {0:F2}/{1:F2}mm", totalReqVMm, allowedMm);
                    warnTxt += " (Baskıda küçültülür)";

                    using (Font wf = new Font("Segoe UI", 7f, FontStyle.Bold))
                    {
                        SizeF wsz = g.MeasureString(warnTxt, wf);
                        RectangleF wr = new RectangleF(rect.Right - wsz.Width - 16f, rect.Y + 4f, wsz.Width + 10f, wsz.Height + 3f);
                        using (GraphicsPath wp = UiRound(wr, wr.Height / 2f))
                        using (Brush wbg = new SolidBrush(Color.FromArgb(225, 185, 28, 28)))
                            g.FillPath(wbg, wp);
                        g.DrawString(warnTxt, wf, Brushes.White, new PointF(wr.X + 5f, wr.Y + 1.5f));
                    }
                }
            }
        }

        private double ComputeAutoSpreadGapMm(string text, string fontName, double textHeightMm, double boldnessMm, double safeSpanMm, bool useTurkishFix)
        {
            if (string.IsNullOrEmpty(text) || textHeightMm <= 0.1) return 0.0;
            FontFamily ff = FontManager.GetFontFamily(string.IsNullOrEmpty(fontName) ? "Trebuchet MS" : fontName);
            FontStyle style = ff.IsStyleAvailable(FontStyle.Bold) ? FontStyle.Bold : FontStyle.Regular;
            float emSize = 100f;
            double refH = 70.0;
            using (GraphicsPath rGp = new GraphicsPath())
            {
                rGp.AddString("H0", ff, (int)style, emSize, new PointF(0, 0), StringFormat.GenericTypographic);
                rGp.Flatten(null, 0.20f);
                RectangleF rb = rGp.GetBounds();
                if (rb.Height > 10f) refH = rb.Height;
            }
            double scaleW = textHeightMm / refH;
            double boldL = boldnessMm > 0 ? boldnessMm / scaleW : 0.0;
            double minClearL = 0.25 / scaleW;
            List<RectangleF> natBounds;
            using (Bitmap bmp = new Bitmap(1, 1))
            using (Graphics gd = Graphics.FromImage(bmp))
            using (Font f = FontManager.CreateFont(string.IsNullOrEmpty(fontName) ? "Trebuchet MS" : fontName, emSize, style, GraphicsUnit.Pixel))
                natBounds = GetNaturalCharBounds(gd, text, f, StringFormat.GenericTypographic);

            double prevR = double.MinValue, minL = double.MaxValue, maxR = double.MinValue;
            int gCnt = 0;
            for (int i = 0; i < text.Length; i++)
            {
                if (text[i] == ' ' || i >= natBounds.Count) continue;
                using (GraphicsPath gp = CreateCharPath(text[i], ff, (int)style, emSize, StringFormat.GenericTypographic, useTurkishFix))
                {
                    gp.Flatten(null, 0.20f);
                    RectangleF cb = gp.GetBounds();
                    if (cb.Width <= 0 || cb.Height <= 0) continue;
                    double ox = natBounds[i].X;
                    if (gCnt > 0 && prevR > double.MinValue)
                    {
                        double req = prevR + minClearL - (cb.Left - boldL);
                        if (ox < req) ox = req;
                    }
                    double cl = ox + cb.Left - boldL;
                    double cr = ox + cb.Right + boldL * 2.0;
                    prevR = ox + cb.Right + boldL;
                    if (cl < minL) minL = cl;
                    if (cr > maxR) maxR = cr;
                    gCnt++;
                }
            }
            if (gCnt <= 1 || maxR <= minL) return 0.0;
            double totalW = (maxR - minL) * scaleW;
            if (totalW >= safeSpanMm) return 0.0;
            double extra = (safeSpanMm - totalW) / (gCnt - 1);
            double maxAuto = (gCnt >= 4) ? 2.60 : 1.50;
            if (extra > maxAuto) extra = maxAuto;
            return (extra > 0.05) ? Math.Round(extra, 2) : 0.0;
        }

        private void ApplyGapBox(NumericUpDown box, bool spreadOn, ref decimal? saved, ref decimal? lastAuto, double computed)
        {
            if (box == null) return;
            if (!spreadOn)
            {
                if (saved.HasValue && lastAuto.HasValue && Math.Abs((double)(box.Value - lastAuto.Value)) < 0.02)
                    box.Value = Math.Max(box.Minimum, Math.Min(box.Maximum, saved.Value));
                saved = null; lastAuto = null;
                return;
            }
            bool eligible = (box.Value >= 0.00m && box.Value <= 0.05m) || (lastAuto.HasValue && Math.Abs((double)(box.Value - lastAuto.Value)) < 0.02);
            if (!eligible) return;
            if (!saved.HasValue) saved = box.Value;
            decimal val = (decimal)computed;
            if (val < box.Minimum) val = box.Minimum;
            if (val > box.Maximum) val = box.Maximum;
            lastAuto = val;
            box.Value = val;
        }

        private void SyncAutoSpreadGaps()
        {
            if (isApplyingAutoGap) return;
            isApplyingAutoGap = true;
            try
            {
                double safeSpan = (currentMode == GeneratorMode.MarkaTipi)
                    ? (5.625 * (310.0 * Math.PI / 180.0))
                    : (6.0369 * (275.0 * Math.PI / 180.0));
                bool trFix = chkSoftG != null && chkSoftG.Checked;
                if (currentMode == GeneratorMode.SiraliKlips)
                {
                    bool onSeq = chkAutoSpreadSeq != null && chkAutoSpreadSeq.Checked;
                    var _syncCust = ParseSeqCustomLabels(); string sNum = _syncCust.Count > 0 ? _syncCust[0] : (numSeqStart != null ? ((int)numSeqStart.Value).ToString("D2") : "01");
                    string sFont = cmbSeqFont != null && cmbSeqFont.SelectedItem != null ? cmbSeqFont.SelectedItem.ToString() : "Trebuchet MS";
                    double sH = numSeqHeight != null ? (double)numSeqHeight.Value : 7.00;
                    double sB = numSeqWidth != null ? (double)numSeqWidth.Value : 0.0;
                    double gSeq = onSeq ? ComputeAutoSpreadGapMm(sNum, sFont, sH, sB, safeSpan, false) : 0.0;
                    ApplyGapBox(numSeqGap, onSeq, ref savedGapSeq, ref lastAutoGapSeq, gSeq);
                }
                else
                {
                    bool onTop = chkAutoSpreadTop != null && chkAutoSpreadTop.Checked;
                    bool onBot = chkAutoSpreadBot != null && chkAutoSpreadBot.Checked;
                    string tStr = ProcessTextWithSoftG(txtTopText.Text ?? "", trFix);
                    string bStr = ProcessTextWithSoftG(string.IsNullOrEmpty(txtBotText.Text) ? "0538 364 92 34" : txtBotText.Text, trFix);
                    string fTop = cmbFontTop != null && cmbFontTop.SelectedItem != null ? cmbFontTop.SelectedItem.ToString() : "Poppins";
                    string fBot = cmbFontBot != null && cmbFontBot.SelectedItem != null ? cmbFontBot.SelectedItem.ToString() : "Poppins";
                    double hTop = numTextHeightTop != null ? (double)numTextHeightTop.Value : 3.50;
                    double hBot = numTextHeightBot != null ? (double)numTextHeightBot.Value : 3.55;
                    double bTop = numWidthScaleTop != null ? (double)numWidthScaleTop.Value : 0.0;
                    double bBot = numWidthScaleBot != null ? (double)numWidthScaleBot.Value : 0.0;
                    double gTop = onTop ? ComputeAutoSpreadGapMm(tStr, fTop, hTop, bTop, safeSpan, trFix) : 0.0;
                    double gBot = onBot ? ComputeAutoSpreadGapMm(bStr, fBot, hBot, bBot, safeSpan, trFix) : 0.0;
                    ApplyGapBox(numCharGapTop, onTop, ref savedGapTop, ref lastAutoGapTop, gTop);
                    ApplyGapBox(numCharGapBot, onBot, ref savedGapBot, ref lastAutoGapBot, gBot);
                }
            }
            finally { isApplyingAutoGap = false; }
        }

        private void UpdateFontPreview()
        {
            if (isApplyingAutoGap) return;
            SyncAutoSpreadGaps();
            double modelH = GetSelectedModelHeightMm();
            bool isDualPlate = modelH > 5.0;
            if (currentMode == GeneratorMode.SiraliKlips)
            {
                string seqFont = cmbSeqFont != null && cmbSeqFont.SelectedItem != null ? cmbSeqFont.SelectedItem.ToString() : "Trebuchet MS";
                double seqH = numSeqHeight != null ? (double)numSeqHeight.Value : 3.80;
                double seqStr = numSeqStretch != null ? (double)numSeqStretch.Value : 100.0;
                if (grpPreview != null) grpPreview.Text = "Önizleme";
                if (lblScaleInfo != null)
                {
                    lblScaleInfo.Text = string.Format(CultureInfo.InvariantCulture,
                "{0}  ·  {1:F2} mm  ·  {2:0.##} mm ({3})",
                seqFont, seqH, modelH, isDualPlate ? "2 Tabla" : "Tek Tabla");
                }
            }
            else
            {
                string fontTop = cmbFontTop != null && cmbFontTop.SelectedItem != null ? cmbFontTop.SelectedItem.ToString() : "Trebuchet MS";
                string fontBot = cmbFontBot != null && cmbFontBot.SelectedItem != null ? cmbFontBot.SelectedItem.ToString() : "Trebuchet MS";
                double hTop = numTextHeightTop != null ? (double)numTextHeightTop.Value : 3.40;
                double hBot = numTextHeightBot != null ? (double)numTextHeightBot.Value : 3.40;

                try
                {
                    if (txtTopText != null) txtTopText.Font = CreateSafeFont(fontTop, 13f);
                    if (txtBotText != null) txtBotText.Font = CreateSafeFont(fontBot, 13f);
                }
                catch { }

                if (grpPreview != null) grpPreview.Text = "Önizleme";

                if (lblScaleInfo != null)
                {
                    if (!isDualPlate)
                    {
                        lblScaleInfo.Text = string.Format(CultureInfo.InvariantCulture, "{0}  ·  {1:F2} mm  ·  {2:0.##} mm Tek", fontTop, hTop, modelH);
                    }
                    else
                    {
                        lblScaleInfo.Text = string.Equals(fontTop, fontBot, StringComparison.OrdinalIgnoreCase)
                            ? string.Format(CultureInfo.InvariantCulture, "{0}  ·  üst {1:F2} mm  ·  alt {2:F2} mm  ·  {3:0.##} mm", fontTop, hTop, hBot, modelH)
                            : string.Format(CultureInfo.InvariantCulture, "Üst: {0} {1:F2} · Alt: {2} {3:F2} · {4:0.##} mm", fontTop, hTop, fontBot, hBot, modelH);
                    }
                }
            }

            if (pnlFontPreview != null)
            {
                pnlFontPreview.Invalidate();
            }
        }

        private void TxtTopText_TextChanged(object sender, EventArgs e)
        {
            // Kullanıcı ne yazarsa yazsın metin kutusundaki yazısına DOKUNMA!
            UpdateFontPreview();
            UpdatePreviewSummary();
        }

        private void TxtBotText_TextChanged(object sender, EventArgs e)
        {
            if (isUpdatingBotText) return;

            string original = txtBotText.Text;
            // Metin kutusuna dokunma, sadece rakamlari al
            string converted = original;

            if (currentMode != GeneratorMode.MarkaTipi)
            {
                string digitsOnly = "";
                foreach (char c in converted) if (char.IsDigit(c)) digitsOnly += c;

                if (digitsOnly.Length == 10 || digitsOnly.Length == 11 || (digitsOnly.Length >= 12 && digitsOnly.StartsWith("90")) || digitsOnly.Length == 15)
                {
                    string formatted = FormatPhoneNumber(digitsOnly);
                    if (!string.IsNullOrEmpty(formatted)) converted = formatted;
                }
            }

            if (converted != original)
            {
                isUpdatingBotText = true;
                int origPos = txtBotText.SelectionStart;
                txtBotText.Text = converted;
                txtBotText.SelectionStart = MapCursorPosition(original, converted, origPos);
                isUpdatingBotText = false;
            }

            UpdateFontPreview();
            UpdatePreviewSummary();
        }

        private static int MapCursorPosition(string original, string converted, int origPos)
        {
            if (string.IsNullOrEmpty(original) || string.IsNullOrEmpty(converted)) return converted != null ? converted.Length : 0;
            if (origPos >= original.Length) return converted.Length;

            int digitsBefore = 0;
            for (int i = 0; i < Math.Min(origPos, original.Length); i++)
            {
                if (char.IsDigit(original[i])) digitsBefore++;
            }
            if (digitsBefore == 0) return Math.Min(origPos, converted.Length);

            int countedDigits = 0;
            for (int i = 0; i < converted.Length; i++)
            {
                if (char.IsDigit(converted[i]))
                {
                    countedDigits++;
                    if (countedDigits == digitsBefore) return Math.Min(i + 1, converted.Length);
                }
            }
            return converted.Length;
        }

        private void AppendLog(string msg)
        {
            if (txtLog.InvokeRequired)
            {
                txtLog.Invoke(new Action<string>(AppendLog), msg);
                return;
            }
            txtLog.AppendText(msg + Environment.NewLine);
        }

        private void BtnBrowseBak_Click(object sender, EventArgs e)
        {
            EnsureEmbeddedTemplatesExtracted();
            using (OpenFileDialog ofd = new OpenFileDialog())
            {
                ofd.Title = "Şablon Dosyasını Seçin (.3mf.bak)";
                ofd.Filter = "3MF Dosyaları (*.3mf;*.3mf.bak)|*.3mf;*.3mf.bak|Tüm Dosyalar (*.*)|*.*";
                string tDir = GetTemplatesDir();
                if (Directory.Exists(tDir)) ofd.InitialDirectory = tDir;
                if (ofd.ShowDialog() == DialogResult.OK)
                {
                    selectedBakPath = ofd.FileName;
                }
            }
        }

        private void BtnOpenFolder_Click(object sender, EventArgs e)
        {
            string targetDir = AppDomain.CurrentDomain.BaseDirectory;
            if (!string.IsNullOrEmpty(lastGeneratedPath) && File.Exists(lastGeneratedPath))
            {
                System.Diagnostics.Process.Start("explorer.exe", "/select,\"" + lastGeneratedPath + "\"");
            }
            else
            {
                System.Diagnostics.Process.Start("explorer.exe", targetDir);
            }
        }

        private void BtnOpenOrca_Click(object sender, EventArgs e)
        {
            if (string.IsNullOrEmpty(lastGeneratedPath) || !File.Exists(lastGeneratedPath))
            {
                MessageBox.Show("Henüz üretilmiş bir .3mf dosyası bulunmamaktadır. Önce dosyayı oluşturunuz.",
                    "Bilgi", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }

            try
            {
                System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo
                {
                    FileName = lastGeneratedPath,
                    UseShellExecute = true
                });
            }
            catch (Exception ex)
            {
                MessageBox.Show("Dosya varsayılan dilimleyici ile açılamadı: " + ex.Message, "Hata", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }

        private static void DrawColorSwatch(Graphics g, int x, int y, int sz, bool isTwoColor, Color c1, Color c2)
        {
            if (isTwoColor)
            {
                int half = sz / 2;
                using (Brush bTop = new SolidBrush(c2))
                using (Brush bBot = new SolidBrush(c1))
                {
                    g.FillRectangle(bTop, x, y, sz, half);
                    g.FillRectangle(bBot, x, y + half, sz, sz - half);
                }
                using (Pen midP = new Pen(Color.FromArgb(140, 0, 0, 0), 1))
                    g.DrawLine(midP, x, y + half, x + sz, y + half);
            }
            else
            {
                using (Brush bBg = new SolidBrush(c1))
                    g.FillRectangle(bBg, x, y, sz, sz);
                using (Brush bFg = new SolidBrush(c2))
                using (Font f = new Font("Segoe UI", Math.Max(7f, sz * 0.52f), FontStyle.Bold))
                {
                    SizeF tsz = g.MeasureString("A", f);
                    g.DrawString("A", f, bFg, x + (sz - tsz.Width) * 0.5f, y + (sz - tsz.Height) * 0.5f);
                }
            }
            using (Pen border = new Pen(Color.FromArgb(140, 100, 116, 139), 1))
                g.DrawRectangle(border, x, y, sz - 1, sz - 1);
        }

        private static string GuessColorName(Color c)
        {
            if (c.R > 220 && c.G > 220 && c.B > 220) return "Beyaz";
            if (c.R < 50 && c.G < 50 && c.B < 50) return "Siyah";
            if (c.R > 200 && c.G > 160 && c.B < 100) return "Sarı";
            if (c.R > 180 && c.G < 80 && c.B < 80) return "Kırmızı";
            if (c.R > 200 && c.G > 80 && c.G < 160 && c.B < 80) return "Turuncu";
            if (c.G > 120 && c.R < 100 && c.B < 120) return "Yeşil";
            if (c.B > 130 && c.R < 100) return "Mavi";
            return ColorToHex(c);
        }

        private static double RelLuminance(Color c)
        {
            Func<double, double> lin = v => { v /= 255.0; return (v <= 0.03928) ? v / 12.92 : Math.Pow((v + 0.055) / 1.055, 2.4); };
            return 0.2126 * lin(c.R) + 0.7152 * lin(c.G) + 0.0722 * lin(c.B);
        }

        private static double ContrastRatio(Color a, Color b)
        {
            double l1 = RelLuminance(a), l2 = RelLuminance(b);
            if (l1 < l2) { double t = l1; l1 = l2; l2 = t; }
            return (l1 + 0.05) / (l2 + 0.05);
        }

        private BasketItem CaptureCurrentBasketItem(bool twoColor, int qty, string c1Hex, string c2Hex, string c3Hex, string cLabel)
        {
            bool useSoftG = (chkSoftG != null && chkSoftG.Checked);
            bool autoSpread = (currentMode == GeneratorMode.SiraliKlips)
                ? (chkAutoSpreadSeq != null && chkAutoSpreadSeq.Checked)
                : (chkAutoSpreadTop != null && chkAutoSpreadTop.Checked);
            string topT = ProcessTextWithSoftG(txtTopText.Text.Trim(), useSoftG);
            string botT = ProcessTextWithSoftG(txtBotText.Text.Trim(), useSoftG);
            return new BasketItem
            {
                Mode = currentMode,
                IsTwoColorBody = twoColor,
                ModelHeightMm = GetSelectedModelHeightMm(),
                TopText = topT,
                BotText = botT,
                FontTop = cmbFontTop != null && cmbFontTop.SelectedItem != null ? cmbFontTop.SelectedItem.ToString() : "Poppins",
                FontBot = cmbFontBot != null && cmbFontBot.SelectedItem != null ? cmbFontBot.SelectedItem.ToString() : "Poppins",
                TextHeightTop = numTextHeightTop != null ? (double)numTextHeightTop.Value : 3.50,
                TextHeightBot = numTextHeightBot != null ? (double)numTextHeightBot.Value : 3.55,
                CharGapTop = numCharGapTop != null ? (double)numCharGapTop.Value : 0.0,
                CharGapBot = numCharGapBot != null ? (double)numCharGapBot.Value : 0.0,
                BoldnessTop = numWidthScaleTop != null ? (double)numWidthScaleTop.Value : 0.0,
                BoldnessBot = numWidthScaleBot != null ? (double)numWidthScaleBot.Value : 0.0,
                StretchTop = numStretchTop != null ? (double)numStretchTop.Value : 100.0,
                StretchBot = numStretchBot != null ? (double)numStretchBot.Value : 100.0,
                UseTurkishFix = useSoftG,
                AutoSpread = autoSpread,
                NoBrim = (chkNoBrim != null && chkNoBrim.Checked),
                LayerHeight = GetSelectedLayerHeight(),
                SeqStart = numSeqStart != null ? (int)numSeqStart.Value : 1,
                SeqEnd = numSeqEnd != null ? (int)numSeqEnd.Value : 10,
                SeqIncludeGender = chkIncludeGender != null && chkIncludeGender.Checked,
                SeqCustomLabels = (currentMode == GeneratorMode.SiraliKlips) ? ParseSeqCustomLabels() : null,
                SeqFont = cmbSeqFont != null && cmbSeqFont.SelectedItem != null ? cmbSeqFont.SelectedItem.ToString() : "Trebuchet MS",
                SeqHeight = numSeqHeight != null ? (double)numSeqHeight.Value : 7.00,
                SeqGap = numSeqGap != null ? (double)numSeqGap.Value : 0.0,
                SeqBoldness = numSeqWidth != null ? (double)numSeqWidth.Value : 0.0,
                SeqStretch = numSeqStretch != null ? (double)numSeqStretch.Value : 100.0,
                EmbossMm = numEmboss != null ? (double)numEmboss.Value : 0.20,
                EmbedMm = numEmbed != null ? (double)numEmbed.Value : 0.60,
                ChamferDeg = numChamfer != null ? (double)numChamfer.Value : 0.0,
                Material = cmbMaterial != null && cmbMaterial.SelectedItem != null ? cmbMaterial.SelectedItem.ToString() : "PLA",
                SpeedProfile = (rbSpeedSlow != null && rbSpeedSlow.Checked) ? "slow" : "fast",
                Color1Hex = c1Hex,
                Color2Hex = c2Hex,
                Color3Hex = c3Hex,
                ColorLabel = cLabel,
                Quantity = Math.Max(1, qty)
            };
        }

        private void RefreshBasketUi(int selectIdx = -1)
        {
            if (lstBasket == null) return;
            lstBasket.Items.Clear();
            int totalKlips = 0;
            foreach (var it in basketItems)
            {
                lstBasket.Items.Add(it.SummaryLine());
                if (it.Mode == GeneratorMode.SiraliKlips)
                {
                    int n;
                    if (it.SeqCustomLabels != null && it.SeqCustomLabels.Count > 0) n = it.SeqCustomLabels.Count;
                    else if (it.SeqStart > it.SeqEnd && !string.IsNullOrEmpty(it.TopText)) n = 1;
                    else n = Math.Max(1, it.SeqEnd - it.SeqStart + 1) + (it.SeqIncludeGender ? 2 : 0);
                    totalKlips += n * it.Quantity;
                }
                else totalKlips += it.Quantity;
            }
            if (selectIdx >= 0 && selectIdx < lstBasket.Items.Count) lstBasket.SelectedIndex = selectIdx;
            if (lblBasketSummary != null) lblBasketSummary.Text = string.Format("{0} kalem · {1} klips", basketItems.Count, totalKlips);
            if (btnOpenBasket != null)
            {
                btnOpenBasket.Text = string.Format("Sepet ({0})", basketItems.Count);
                if (btnOpenBasket is ModernButton)
                    ((ModernButton)btnOpenBasket).Kind = (basketItems.Count > 0) ? ButtonKind.Primary : ButtonKind.Secondary;
            }
        }

        private Panel toastPanel;
        private Label toastLabel;
        private System.Windows.Forms.Timer toastTimer;

        private void ShowToast(string message)
        {
            if (this.IsDisposed) return;
            if (toastPanel == null)
            {
                toastPanel = new Panel
                {
                    BackColor = Color.FromArgb(22, 163, 74),
                    Height = 38,
                    Visible = false
                };
                toastLabel = new Label
                {
                    AutoSize = true,
                    ForeColor = Color.White,
                    BackColor = Color.Transparent,
                    Font = UiF(9.5f, true),
                    Location = new Point(14, 9),
                    UseMnemonic = false
                };
                toastPanel.Controls.Add(toastLabel);
                this.Controls.Add(toastPanel);
            }
            toastLabel.Text = "✓  " + message;
            toastPanel.Width = Math.Max(190, toastLabel.PreferredWidth + 28);
            int x = (btnAddToBasket != null)
                ? Math.Max(UiMargin, Math.Min(this.ClientSize.Width - toastPanel.Width - UiMargin, btnAddToBasket.Left))
                : (this.ClientSize.Width - toastPanel.Width - UiMargin);
            int y = (btnAddToBasket != null && btnAddToBasket.Parent != null)
                ? (btnAddToBasket.Parent.Top - toastPanel.Height - 10)
                : (this.ClientSize.Height - 110);
            toastPanel.Location = new Point(x, y);
            toastPanel.Visible = true;
            toastPanel.BringToFront();

            if (toastTimer == null)
            {
                toastTimer = new System.Windows.Forms.Timer { Interval = 1800 };
                toastTimer.Tick += (s, e) =>
                {
                    toastTimer.Stop();
                    if (toastPanel != null && !toastPanel.IsDisposed) toastPanel.Visible = false;
                };
            }
            toastTimer.Stop();
            toastTimer.Start();
        }

        private void BtnAddToBasket_Click(object sender, EventArgs e)
        {
            bool isDualPlate = GetSelectedModelHeightMm() > 5.0;
            if (currentMode != GeneratorMode.SiraliKlips && (string.IsNullOrWhiteSpace(txtTopText.Text) || (isDualPlate && string.IsNullOrWhiteSpace(txtBotText.Text))))
            {
                MessageBox.Show(isDualPlate ? "Lütfen üst ve alt yazı alanlarını doldurunuz." : "Lütfen yazı alanını doldurunuz.", "Uyarı", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            using (Form dlg = new Form())
            {
                dlg.Text = "Sepete Ekle";
                dlg.ClientSize = new Size(340, 148);
                dlg.FormBorderStyle = FormBorderStyle.FixedDialog;
                dlg.StartPosition = FormStartPosition.CenterParent;
                dlg.MaximizeBox = false; dlg.MinimizeBox = false;
                dlg.BackColor = UiCard;

                RadioButton rbDuz = new RadioButton { Text = "Tek Renk (Düz)", Location = new Point(16, 16), AutoSize = true, Checked = !isDualPlate, Font = UiF(9f) };
                RadioButton rbCift = new RadioButton { Text = "Çift Renk (Şeritli)", Location = new Point(156, 16), AutoSize = true, Checked = isDualPlate, Enabled = isDualPlate, Font = UiF(9f) };
                Label lblQ = new Label { Text = "Adet / Set:", Location = new Point(16, 54), AutoSize = true, Font = UiF(9f) };
                NumericUpDown numQ = new NumericUpDown { Location = new Point(110, 50), Size = new Size(80, 26), Minimum = 1, Maximum = 500, Value = 1, Font = UiF(9.5f) };
                Button btnOk = new Button { Text = "Ekle", DialogResult = DialogResult.OK, Location = new Point(150, 98), Size = new Size(85, 32) };
                Button btnCan = new Button { Text = "İptal", DialogResult = DialogResult.Cancel, Location = new Point(240, 98), Size = new Size(85, 32) };
                dlg.Controls.AddRange(new Control[] { rbDuz, rbCift, lblQ, numQ, btnOk, btnCan });
                dlg.AcceptButton = btnOk; dlg.CancelButton = btnCan;
                if (dlg.ShowDialog(this) != DialogResult.OK) return;

                bool twoColor = rbCift.Checked;
                string c1 = ColorToHex(twoColor ? dualBotColor : flatBgColor);
                string c2 = ColorToHex(twoColor ? dualTopColor : flatTextColor);
                string c3 = twoColor ? (isDualTextCross ? "CROSS" : ColorToHex(dualTextColor)) : c2;
                string cLbl = twoColor
                    ? (GuessColorName(dualBotColor) + "-" + GuessColorName(dualTopColor) + " / " + (isDualTextCross ? "Çapraz" : GuessColorName(dualTextColor)))
                    : (GuessColorName(flatBgColor) + " / " + GuessColorName(flatTextColor));
                basketItems.Add(CaptureCurrentBasketItem(twoColor, (int)numQ.Value, c1, c2, c3, cLbl));
                RefreshBasketUi(basketItems.Count - 1);
                ShowToast(string.Format("Sepete eklendi ({0} kalem)", basketItems.Count));
            }
        }

        private void LoadPrinterSlotsData(out bool[] checks, out Color[] colors, out string[] names)
        {
            checks = new bool[] { true, true, true, true };
            colors = new Color[] { Color.FromArgb(250, 204, 21), Color.FromArgb(220, 38, 38), Color.FromArgb(17, 24, 39), Color.White };
            names = new string[] { "Sarı", "Kırmızı", "Siyah", "Beyaz" };
            try
            {
                string slotsFile = Path.Combine(GetUserSettingsDir(), "combinator_slots.txt");
                if (File.Exists(slotsFile))
                {
                    string[] lines = File.ReadAllLines(slotsFile, Encoding.UTF8);
                    for (int i = 0; i < Math.Min(4, lines.Length); i++)
                    {
                        string[] parts = lines[i].Split('|');
                        if (parts.Length >= 3)
                        {
                            bool chk;
                            if (bool.TryParse(parts[0], out chk)) checks[i] = chk;
                            colors[i] = ColorTranslator.FromHtml(parts[1]);
                            names[i] = parts[2];
                        }
                    }
                }
            }
            catch { }
        }

        private void RefreshPrinterSlotChips()
        {
            bool[] checks; Color[] colors; string[] names;
            LoadPrinterSlotsData(out checks, out colors, out names);
            for (int i = 0; i < 4; i++)
            {
                if (printerSlotChips[i] == null) continue;
                printerSlotChips[i].BackColor = colors[i];
                printerSlotChips[i].Invalidate();
                string hex = ColorToHex(colors[i]);
                if (uiTips != null)
                    uiTips.SetToolTip(printerSlotChips[i], string.Format("Yazıcı Slot {0}: {1} ({2})\nDeğiştirmek için tıklayın (4-Renk Komb. ile senkron).", i + 1, names[i], hex));
            }
            RefreshColorPresetsFromPrinterSlots(true);
        }

        private void OnPrinterSlotChipClick(int slotIdx)
        {
            bool[] checks; Color[] colors; string[] names;
            LoadPrinterSlotsData(out checks, out colors, out names);
            using (ColorDialog cd = new ColorDialog { Color = colors[slotIdx], FullOpen = true })
            {
                if (cd.ShowDialog(this) == DialogResult.OK)
                {
                    colors[slotIdx] = cd.Color;
                    names[slotIdx] = GuessColorName(cd.Color);
                    try
                    {
                        string dir = GetUserSettingsDir();
                        if (!Directory.Exists(dir)) Directory.CreateDirectory(dir);
                        string[] lines = new string[4];
                        for (int i = 0; i < 4; i++)
                            lines[i] = string.Format("{0}|{1}|{2}", checks[i], ColorToHex(colors[i]), names[i].Replace("|", " ").Trim());
                        File.WriteAllLines(Path.Combine(dir, "combinator_slots.txt"), lines, Encoding.UTF8);
                    }
                    catch { }
                    RefreshPrinterSlotChips();
                }
            }
        }

        private void RefreshColorTempButtonState()
        {
            EnsureColorTempOverridesLoaded();
            if (btnColorTemp == null || cmbMaterial == null || cmbMaterial.SelectedItem == null) return;
            string mat = cmbMaterial.SelectedItem.ToString().ToUpperInvariant();
            int count = 0;
            StringBuilder sb = new StringBuilder();
            foreach (var kv in ColorTempOverrides)
            {
                if (kv.Key.StartsWith(mat + "|", StringComparison.OrdinalIgnoreCase) && kv.Value != null && kv.Value.Length >= 2)
                {
                    count++;
                    string hex = kv.Key.Substring(mat.Length + 1);
                    sb.AppendLine(string.Format("• {0}: İlk {1}°C / Devam {2}°C", hex, kv.Value[0], kv.Value[1]));
                }
            }
            btnColorTemp.Text = (count > 0) ? "Renk Isısı*" : "Renk Isısı";
            btnColorTemp.ForeColor = (count > 0) ? UiAccent : UiTextSoft;
            string tip = (count > 0)
                ? string.Format("{0} için {1} renkte özel sıcaklık aktif:\n{2}", mat, count, sb.ToString().TrimEnd())
                : "Seçili malzeme için renk/slot bazlı özel nozül sıcaklığı (ilk katman / devam) ayarlar.";
            uiTips.SetToolTip(btnColorTemp, tip);
        }

        private void ShowColorTempOverridesDialog()
        {
            EnsureColorTempOverridesLoaded();
            string mat = (cmbMaterial != null && cmbMaterial.SelectedItem != null) ? cmbMaterial.SelectedItem.ToString() : "PLA";
            int defInit, defNorm;
            GetDefaultNozzleTemps(mat, out defInit, out defNorm);

            List<string> hexList = new List<string>();
            Action<string> addHex = h =>
            {
                if (string.IsNullOrEmpty(h)) return;
                string norm = h.Trim().ToUpperInvariant();
                if (!hexList.Contains(norm)) hexList.Add(norm);
            };
            Action<Color> addCol = c => addHex(ColorToHex(c));
            bool[] sc; Color[] sCols; string[] sNames;
            LoadPrinterSlotsData(out sc, out sCols, out sNames);
            for (int si = 0; si < 4; si++) addCol(sCols[si]);

            using (Form dlg = new Form())
            {
                dlg.Text = string.Format("Renk / Slot Bazlı Nozül Sıcaklığı ({0})", mat);
                int rowH = 38;
                int listH = Math.Max(120, Math.Min(320, hexList.Count * rowH + 12));
                dlg.ClientSize = new Size(520, 125 + listH);
                dlg.FormBorderStyle = FormBorderStyle.FixedDialog;
                dlg.StartPosition = FormStartPosition.CenterParent;
                dlg.MaximizeBox = false; dlg.MinimizeBox = false;
                dlg.BackColor = UiBg;

                Label lblInfo = new Label
                {
                    Text = string.Format("{0} varsayılanı: İlk Katman {1}°C / Devam {2}°C. Sadece değiştirmek istediğiniz rengi işaretleyin:", mat, defInit, defNorm),
                    Location = new Point(16, 14),
                    Size = new Size(488, 34),
                    Font = UiF(8.75f),
                    ForeColor = UiTextSoft
                };

                Panel pnlRows = new Panel
                {
                    Location = new Point(16, 54),
                    Size = new Size(488, listH),
                    AutoScroll = true,
                    BackColor = UiCard,
                    BorderStyle = BorderStyle.FixedSingle
                };

                List<CheckBox> chkList = new List<CheckBox>();
                List<NumericUpDown> numInitList = new List<NumericUpDown>();
                List<NumericUpDown> numNormList = new List<NumericUpDown>();

                Action<int, string> addRowToPanel = (rowIdx, hex) =>
                {
                    Color col = Color.White;
                    try { col = ColorTranslator.FromHtml(hex); } catch { }
                    string key = mat.ToUpperInvariant() + "|" + hex;
                    int[] ov;
                    bool hasOv = ColorTempOverrides.TryGetValue(key, out ov) && ov != null && ov.Length >= 2;
                    int curInit = hasOv ? ov[0] : defInit;
                    int curNorm = hasOv ? ov[1] : defNorm;

                    int y = 8 + rowIdx * rowH - pnlRows.VerticalScroll.Value;
                    CheckBox chk = new CheckBox { Text = "", Location = new Point(10, y + 6), Size = new Size(20, 20), Checked = hasOv };
                    Panel sw = new Panel { Location = new Point(34, y + 4), Size = new Size(22, 22), BackColor = col, BorderStyle = BorderStyle.FixedSingle };
                    Label lblCol = new Label { Text = string.Format("{0} ({1})", GuessColorName(col), hex), Location = new Point(64, y + 6), Size = new Size(155, 20), Font = UiF(8.75f, true), ForeColor = UiText };
                    Label lblL1 = new Label { Text = "İlk:", Location = new Point(224, y + 6), Size = new Size(26, 20), Font = UiF(8.5f), ForeColor = UiMuted };
                    NumericUpDown nInit = new NumericUpDown { Location = new Point(252, y + 3), Size = new Size(64, 24), Minimum = 170, Maximum = 290, Value = Math.Max(170, Math.Min(290, curInit)), Enabled = hasOv, Font = UiF(8.75f) };
                    Label lblL2 = new Label { Text = "Devam:", Location = new Point(324, y + 6), Size = new Size(46, 20), Font = UiF(8.5f), ForeColor = UiMuted };
                    NumericUpDown nNorm = new NumericUpDown { Location = new Point(372, y + 3), Size = new Size(64, 24), Minimum = 170, Maximum = 290, Value = Math.Max(170, Math.Min(290, curNorm)), Enabled = hasOv, Font = UiF(8.75f) };
                    Label lblC = new Label { Text = "°C", Location = new Point(440, y + 6), Size = new Size(24, 20), Font = UiF(8.5f), ForeColor = UiMuted };

                    chk.CheckedChanged += (s, e) => { nInit.Enabled = chk.Checked; nNorm.Enabled = chk.Checked; };
                    pnlRows.Controls.AddRange(new Control[] { chk, sw, lblCol, lblL1, nInit, lblL2, nNorm, lblC });
                    chkList.Add(chk);
                    numInitList.Add(nInit);
                    numNormList.Add(nNorm);
                };

                for (int i = 0; i < hexList.Count; i++) addRowToPanel(i, hexList[i]);

                int btnY = 68 + listH;
                Button btnAddColor = new Button { Text = "Renk Ekle...", Location = new Point(16, btnY), Size = new Size(100, 34), Font = UiF(8.75f) };
                Button btnReset = new Button { Text = "Tümünü Sıfırla", Location = new Point(122, btnY), Size = new Size(116, 34), Font = UiF(8.75f) };
                Button btnSave = new Button { Text = "Kaydet", Location = new Point(316, btnY), Size = new Size(96, 34), DialogResult = DialogResult.OK, Font = UiF(9f, true) };
                Button btnCancel = new Button { Text = "İptal", Location = new Point(418, btnY), Size = new Size(86, 34), DialogResult = DialogResult.Cancel };

                btnAddColor.Click += (s, e) =>
                {
                    using (ColorDialog cd = new ColorDialog { FullOpen = true })
                    {
                        if (cd.ShowDialog(dlg) == DialogResult.OK)
                        {
                            string newHex = ColorToHex(cd.Color).ToUpperInvariant();
                            if (!hexList.Contains(newHex))
                            {
                                hexList.Add(newHex);
                                addRowToPanel(hexList.Count - 1, newHex);
                            }
                            int idx = hexList.IndexOf(newHex);
                            if (idx >= 0 && idx < chkList.Count) chkList[idx].Checked = true;
                        }
                    }
                };

                btnReset.Click += (s, e) =>
                {
                    for (int i = 0; i < chkList.Count; i++)
                    {
                        chkList[i].Checked = false;
                        numInitList[i].Value = defInit;
                        numNormList[i].Value = defNorm;
                    }
                };

                dlg.Controls.AddRange(new Control[] { lblInfo, pnlRows, btnAddColor, btnReset, btnSave, btnCancel });
                dlg.AcceptButton = btnSave;
                dlg.CancelButton = btnCancel;
                if (dlg.ShowDialog(this) == DialogResult.OK)
                {
                    for (int i = 0; i < hexList.Count; i++)
                    {
                        string key = mat.ToUpperInvariant() + "|" + hexList[i];
                        if (chkList[i].Checked)
                            ColorTempOverrides[key] = new int[] { (int)numInitList[i].Value, (int)numNormList[i].Value };
                        else
                            ColorTempOverrides.Remove(key);
                    }
                    SaveColorTempOverrides();
                    RefreshColorTempButtonState();
                }
            }
        }

        private void ShowColorCombinatorDialog()
        {
            using (Form dlg = new Form())
            {
                dlg.Text = "4-Renk Akıllı Kombinasyon Üretici";
                dlg.ClientSize = new Size(820, 480);
                dlg.FormBorderStyle = FormBorderStyle.FixedDialog;
                dlg.StartPosition = FormStartPosition.CenterParent;
                dlg.MaximizeBox = false; dlg.MinimizeBox = false;
                dlg.BackColor = UiBg;

                Color[] slotColors = { Color.FromArgb(250, 204, 21), Color.FromArgb(220, 38, 38), Color.FromArgb(17, 24, 39), Color.White };
                string[] slotNames = { "Sarı", "Kırmızı", "Siyah", "Beyaz" };
                bool[] slotChecked = { true, true, true, true };
                string slotsFile = Path.Combine(GetUserSettingsDir(), "combinator_slots.txt");
                try
                {
                    if (File.Exists(slotsFile))
                    {
                        string[] lines = File.ReadAllLines(slotsFile, Encoding.UTF8);
                        for (int i = 0; i < Math.Min(4, lines.Length); i++)
                        {
                            string[] parts = lines[i].Split('|');
                            if (parts.Length >= 3)
                            {
                                bool chk;
                                if (bool.TryParse(parts[0], out chk)) slotChecked[i] = chk;
                                slotColors[i] = ColorTranslator.FromHtml(parts[1]);
                                slotNames[i] = parts[2];
                            }
                        }
                    }
                }
                catch { }

                CheckBox[] slotChecks = new CheckBox[4];
                Button[] slotBtns = new Button[4];
                TextBox[] slotTxts = new TextBox[4];

                Action saveSlots = () =>
                {
                    try
                    {
                        string[] lines = new string[4];
                        for (int i = 0; i < 4; i++)
                            lines[i] = string.Format("{0}|{1}|{2}", slotChecks[i].Checked, ColorToHex(slotColors[i]), slotTxts[i].Text.Replace("|", " ").Trim());
                        File.WriteAllLines(slotsFile, lines, Encoding.UTF8);
                        RefreshPrinterSlotChips();
                    }
                    catch { }
                };

                for (int i = 0; i < 4; i++)
                {
                    int idx = i;
                    int y = 16 + i * 34;
                    slotChecks[i] = new CheckBox { Text = string.Format("Slot {0}", i + 1), Location = new Point(16, y + 4), Size = new Size(68, 22), Checked = slotChecked[i], Font = UiF(9f) };
                    slotBtns[i] = new Button { Location = new Point(90, y), Size = new Size(34, 26), BackColor = slotColors[i], FlatStyle = FlatStyle.Flat };
                    slotTxts[i] = new TextBox { Text = slotNames[i], Location = new Point(132, y + 2), Size = new Size(100, 24), Font = UiF(9f) };
                    slotChecks[i].CheckedChanged += (s, e) => saveSlots();
                    slotTxts[i].TextChanged += (s, e) => saveSlots();
                    slotBtns[i].Click += (s, e) =>
                    {
                        using (ColorDialog cd = new ColorDialog { Color = slotColors[idx], FullOpen = true })
                        {
                            if (cd.ShowDialog(dlg) == DialogResult.OK)
                            {
                                slotColors[idx] = cd.Color;
                                slotBtns[idx].BackColor = cd.Color;
                                slotTxts[idx].Text = GuessColorName(cd.Color);
                                saveSlots();
                            }
                        }
                    };
                    dlg.Controls.AddRange(new Control[] { slotChecks[i], slotBtns[i], slotTxts[i] });
                }

                CheckBox chkTwoColor = new CheckBox { Text = "Çift Renkli (tekrarsız)", Location = new Point(256, 20), AutoSize = true, Checked = true, Font = UiF(9f) };
                CheckBox chkTwoColCross = new CheckBox { Text = "Çift Yazı: Çapraz", Location = new Point(392, 108), AutoSize = true, Checked = isDualTextCross, Font = UiF(8.5f) };
                dlg.Controls.Add(chkTwoColCross);
                CheckBox chkSolidContrast = new CheckBox { Text = "Düz Zemin + Kontrast Yazı", Location = new Point(256, 48), AutoSize = true, Checked = true, Font = UiF(9f) };
                CheckBox chkFilterDark = new CheckBox { Text = "Düşük kontrastlıları gizle (isteğe bağlı)", Location = new Point(256, 76), AutoSize = true, Checked = false, Font = UiF(8.75f) };
                Label lblQty = new Label { Text = "Her biri adet:", Location = new Point(256, 110), AutoSize = true, Font = UiF(9f) };
                NumericUpDown numQty = new NumericUpDown { Location = new Point(350, 106), Size = new Size(70, 24), Minimum = 1, Maximum = 200, Value = 1, Font = UiF(9f) };
                Button btnBuildList = new Button { Text = "Kombinasyonları Üret", Location = new Point(16, 158), Size = new Size(240, 32), Font = UiF(9f, true) };
                Button btnClearCombos = new Button { Text = "Kombinasyonları Kaldır", Location = new Point(264, 158), Size = new Size(240, 32), Font = UiF(9f) };
                dlg.Controls.Add(btnClearCombos);
                Panel pnlComboList = new Panel
                {
                    Location = new Point(16, 198),
                    Size = new Size(488, 224),
                    BackColor = UiCard,
                    BorderStyle = BorderStyle.FixedSingle
                };
                VScrollBar vScroll = new VScrollBar
                {
                    Dock = DockStyle.Right,
                    Minimum = 0,
                    Maximum = 0,
                    SmallChange = 30,
                    LargeChange = 120,
                    Visible = false
                };
                Panel pnlComboInner = new Panel
                {
                    Location = new Point(0, 0),
                    Size = new Size(468, 222),
                    BackColor = UiCard
                };
                pnlComboList.Controls.Add(pnlComboInner);
                pnlComboList.Controls.Add(vScroll);

                Action syncScrollLayout = () =>
                {
                    int totalH = pnlComboInner.Height;
                    int viewH = pnlComboList.ClientSize.Height;
                    if (totalH > viewH)
                    {
                        vScroll.Visible = true;
                        vScroll.Minimum = 0;
                        vScroll.LargeChange = viewH;
                        vScroll.SmallChange = 30;
                        vScroll.Maximum = totalH - 1;
                        int maxVal = Math.Max(0, totalH - viewH);
                        if (vScroll.Value > maxVal) vScroll.Value = maxVal;
                        pnlComboInner.Top = -vScroll.Value;
                    }
                    else
                    {
                        vScroll.Visible = false;
                        vScroll.Value = 0;
                        pnlComboInner.Top = 0;
                    }
                };
                vScroll.ValueChanged += (s, e) =>
                {
                    int maxVal = Math.Max(0, pnlComboInner.Height - pnlComboList.ClientSize.Height);
                    int val = Math.Max(0, Math.Min(maxVal, vScroll.Value));
                    pnlComboInner.Top = -val;
                };
                Action<int> handleWheel = delta =>
                {
                    if (!vScroll.Visible) return;
                    int maxVal = Math.Max(0, pnlComboInner.Height - pnlComboList.ClientSize.Height);
                    int step = (delta > 0) ? -30 : 30;
                    int next = Math.Max(0, Math.Min(maxVal, vScroll.Value + step));
                    vScroll.Value = next;
                };
                pnlComboList.MouseWheel += (s, e) => handleWheel(e.Delta);
                pnlComboInner.MouseWheel += (s, e) => handleWheel(e.Delta);

                Button btnSelectAll = new Button { Text = "Tümünü Seç", Location = new Point(16, 432), Size = new Size(110, 34), Font = UiF(8.75f) };
                Button btnDeselectAll = new Button { Text = "Seçimi Bırak", Location = new Point(132, 432), Size = new Size(110, 34), Font = UiF(8.75f) };
                Button btnAddSel = new Button { Text = "Seçilenleri Sepete Ekle", Location = new Point(250, 432), Size = new Size(168, 34), DialogResult = DialogResult.OK, Font = UiF(9f, true) };
                Button btnClose = new Button { Text = "Kapat", Location = new Point(424, 432), Size = new Size(80, 34), DialogResult = DialogResult.Cancel };

                List<BasketItem> generated = new List<BasketItem>();
                List<bool> checkedFlags = new List<bool>();
                List<CheckBox> rowChecks = new List<CheckBox>();
                List<NumericUpDown> rowQtyNums = new List<NumericUpDown>();
                Action onRowChanged = null;

                Action<BasketItem> addComboRow = item =>
                {
                    int idx = generated.Count;
                    generated.Add(item);
                    checkedFlags.Add(true);
                    int y = 4 + idx * 30;

                    CheckBox chk = new CheckBox { Text = "", Location = new Point(8, y + 6), Size = new Size(18, 18), Checked = true };
                    Panel sw = new Panel { Location = new Point(30, y + 4), Size = new Size(20, 20), BackColor = UiCard };
                    Color c1 = ColorTranslator.FromHtml(item.Color1Hex);
                    Color c2 = ColorTranslator.FromHtml(item.Color2Hex);
                    bool twoCol = item.IsTwoColorBody;
                    sw.Paint += (s, pe) => DrawColorSwatch(pe.Graphics, 0, 0, 20, twoCol, c1, c2);

                    string txt = (twoCol ? "[Çift Renk] " : "[Düz] ") + item.ColorLabel;
                    Label lbl = new Label
                    {
                        Text = txt,
                        Location = new Point(56, y + 6),
                        Size = new Size(322, 18),
                        Font = UiF(8.75f),
                        ForeColor = UiText,
                        UseMnemonic = false,
                        AutoEllipsis = true,
                        Cursor = Cursors.Hand
                    };
                    NumericUpDown nq = new NumericUpDown
                    {
                        Location = new Point(382, y + 3),
                        Size = new Size(56, 24),
                        Minimum = 1,
                        Maximum = 200,
                        Value = numQty.Value,
                        Font = UiF(8.75f)
                    };
                    Label lblAd = new Label { Text = "ad.", Location = new Point(440, y + 6), Size = new Size(22, 18), Font = UiF(8f), ForeColor = UiMuted };

                    chk.CheckedChanged += (s, e) =>
                    {
                        checkedFlags[idx] = chk.Checked;
                        nq.Enabled = chk.Checked;
                        if (onRowChanged != null) onRowChanged();
                    };
                    lbl.Click += (s, e) => { chk.Checked = !chk.Checked; };
                    lbl.MouseWheel += (s, e) => handleWheel(e.Delta);
                    sw.MouseWheel += (s, e) => handleWheel(e.Delta);
                    chk.MouseWheel += (s, e) => handleWheel(e.Delta);
                    nq.MouseWheel += (s, e) => { var hm = e as HandledMouseEventArgs; if (hm != null) hm.Handled = true; handleWheel(e.Delta); };

                    pnlComboInner.Controls.AddRange(new Control[] { chk, sw, lbl, nq, lblAd });
                    rowChecks.Add(chk);
                    rowQtyNums.Add(nq);
                };

                Action rebuildCombos = () =>
                {
                    pnlComboInner.SuspendLayout();
                    pnlComboInner.Controls.Clear();
                    pnlComboInner.Top = 0;
                    vScroll.Value = 0;
                    generated.Clear();
                    checkedFlags.Clear();
                    rowChecks.Clear();
                    rowQtyNums.Clear();
                    List<int> active = new List<int>();
                    for (int i = 0; i < 4; i++) if (slotChecks[i].Checked) active.Add(i);

                    List<BasketItem> solidList = new List<BasketItem>();
                    if (chkSolidContrast.Checked)
                    {
                        for (int i = 0; i < active.Count; i++)
                        {
                            for (int j = 0; j < active.Count; j++)
                            {
                                if (i == j) continue;
                                int a = active[i], b = active[j];
                                if (chkFilterDark.Checked && RelLuminance(slotColors[a]) < 0.08 && RelLuminance(slotColors[b]) < 0.08) continue;
                                if (chkFilterDark.Checked && ContrastRatio(slotColors[a], slotColors[b]) < 2.5) continue;
                                string lbl = slotTxts[a].Text.Trim() + " zemin / " + slotTxts[b].Text.Trim() + " yazı";
                                solidList.Add(CaptureCurrentBasketItem(false, (int)numQty.Value, ColorToHex(slotColors[a]), ColorToHex(slotColors[b]), ColorToHex(slotColors[b]), lbl));
                            }
                        }
                        solidList.Sort((x, y) => ContrastRatio(ColorTranslator.FromHtml(y.Color1Hex), ColorTranslator.FromHtml(y.Color2Hex))
                            .CompareTo(ContrastRatio(ColorTranslator.FromHtml(x.Color1Hex), ColorTranslator.FromHtml(x.Color2Hex))));
                    }

                    List<BasketItem> twoColList = new List<BasketItem>();
                    if (chkTwoColor.Checked)
                    {
                        for (int i = 0; i < active.Count; i++)
                        {
                            for (int j = i + 1; j < active.Count; j++)
                            {
                                int a = active[i], b = active[j];
                                if (chkFilterDark.Checked && RelLuminance(slotColors[a]) < 0.08 && RelLuminance(slotColors[b]) < 0.08) continue;
                                if (chkFilterDark.Checked && ContrastRatio(slotColors[a], slotColors[b]) < 1.04) continue;
                                string c3Hex;
                                string lbl;
                                if (chkTwoColCross.Checked && currentMode != GeneratorMode.SiraliKlips)
                                {
                                    c3Hex = "CROSS";
                                    lbl = slotTxts[a].Text.Trim() + "-" + slotTxts[b].Text.Trim() + " / Çapraz";
                                }
                                else
                                {
                                    string dtHex = ColorToHex(dualTextColor);
                                    int bestSlotIdx = -1;
                                    for (int k = 0; k < active.Count; k++)
                                    {
                                        if (string.Equals(ColorToHex(slotColors[active[k]]), dtHex, StringComparison.OrdinalIgnoreCase))
                                        {
                                            bestSlotIdx = active[k];
                                            break;
                                        }
                                    }
                                    if (bestSlotIdx < 0)
                                    {
                                        double bestScore = -1.0;
                                        for (int k = 0; k < active.Count; k++)
                                        {
                                            int sIdx = active[k];
                                            double sc = Math.Min(ContrastRatio(slotColors[a], slotColors[sIdx]), ContrastRatio(slotColors[b], slotColors[sIdx]));
                                            if (sc > bestScore) { bestScore = sc; bestSlotIdx = sIdx; }
                                        }
                                    }
                                    if (bestSlotIdx < 0) bestSlotIdx = b;
                                    c3Hex = ColorToHex(slotColors[bestSlotIdx]);
                                    lbl = slotTxts[a].Text.Trim() + "-" + slotTxts[b].Text.Trim() + " / " + slotTxts[bestSlotIdx].Text.Trim();
                                }
                                twoColList.Add(CaptureCurrentBasketItem(true, (int)numQty.Value, ColorToHex(slotColors[a]), ColorToHex(slotColors[b]), c3Hex, lbl));
                            }
                        }
                        twoColList.Sort((x, y) => ContrastRatio(ColorTranslator.FromHtml(y.Color1Hex), ColorTranslator.FromHtml(y.Color2Hex))
                            .CompareTo(ContrastRatio(ColorTranslator.FromHtml(x.Color1Hex), ColorTranslator.FromHtml(x.Color2Hex))));
                    }

                    foreach (var it in solidList) addComboRow(it);
                    foreach (var it in twoColList) addComboRow(it);
                    pnlComboInner.Height = Math.Max(pnlComboList.ClientSize.Height, 8 + generated.Count * 30);
                    pnlComboInner.ResumeLayout();
                    syncScrollLayout();
                };
                numQty.ValueChanged += (s, e) =>
                {
                    foreach (var nq in rowQtyNums) nq.Value = numQty.Value;
                };
                btnBuildList.Click += (s, e) => rebuildCombos();
                chkTwoColCross.CheckedChanged += (s, e) => { rebuildCombos(); if (onRowChanged != null) onRowChanged(); };
                btnClearCombos.Click += (s, e) =>
                {
                    generated.Clear();
                    checkedFlags.Clear();
                    rowChecks.Clear();
                    rowQtyNums.Clear();
                    pnlComboInner.Controls.Clear();
                    pnlComboInner.Height = pnlComboList.ClientSize.Height;
                    syncScrollLayout();
                    if (onRowChanged != null) onRowChanged();
                };
                rebuildCombos();

                Label lblMultiTitle = new Label
                {
                    Text = "Çoklu İsim / Numara Listesi",
                    Location = new Point(522, 16),
                    Size = new Size(184, 18),
                    Font = UiF(9f, true),
                    ForeColor = UiText,
                    BackColor = UiBg
                };
                ModernButton btnMultiHelp = UiButton(dlg, "Nasıl yapılır?", "", ButtonKind.Secondary, 710, 12, 94, 24);
                btnMultiHelp.Font = UiF(8f, true);
                btnMultiHelp.Click += (s, e) =>
                {
                    string helpMsg =
                        "Her satıra bir iş yazılır. Yazılan her satır, solda işaretli tüm renk kombinasyonlarıyla çarpılarak sepete eklenir.\n\n" +
                        "1) ÜST | ALT formatı:\n" +
                        "   İsimli klips (ana mod Marka Tipi seçiliyse Marka klipsi) olarak işlenir.\n" +
                        "   Örnek:  AHMET YILMAZ | 0532 111 22 33\n\n" +
                        "2) 01-10 formatı:\n" +
                        "   Sıralı numara aralığı olarak işlenir (01'den 10'a kadar).\n\n" +
                        "3) Tek kelime / numara (DİŞİ, ERKEK, 07 vb.):\n" +
                        "   Sıralı tek etiket olarak işlenir.\n\n" +
                        "4) Liste boş bırakılırsa veya değiştirilmezse:\n" +
                        "   Ana ekrandaki mevcut yazı kullanılır (varsayılan olarak ana ekrandaki yazı kutuya dolu gelir).";
                    MessageBox.Show(dlg, helpMsg, "Çoklu Liste Nasıl Kullanılır?", MessageBoxButtons.OK, MessageBoxIcon.Information);
                };
                Label lblMultiHint = new Label
                {
                    Text = "Örnek:  AHMET YILMAZ | 0532 111 22 33\n             01-10   veya   DİŞİ",
                    Location = new Point(522, 36),
                    Size = new Size(282, 30),
                    Font = UiF(8f),
                    ForeColor = UiMuted,
                    BackColor = UiBg
                };
                string defMulti;
                if (currentMode == GeneratorMode.SiraliKlips)
                {
                    defMulti = string.Format("{0:D2}-{1:D2}", (int)numSeqStart.Value, (int)numSeqEnd.Value);
                }
                else
                {
                    string tt0 = txtTopText != null ? txtTopText.Text.Trim() : "";
                    string bb0 = txtBotText != null ? txtBotText.Text.Trim() : "";
                    defMulti = (tt0.Length > 0 || bb0.Length > 0) ? (tt0 + " | " + bb0) : "";
                }
                TextBox txtMultiNames = new TextBox
                {
                    Multiline = true,
                    ScrollBars = ScrollBars.Vertical,
                    AcceptsReturn = true,
                    WordWrap = false,
                    Location = new Point(522, 70),
                    Size = new Size(282, 326),
                    Font = UiF(9.5f),
                    ForeColor = UiText,
                    BackColor = UiCard,
                    BorderStyle = BorderStyle.FixedSingle,
                    Text = defMulti
                };
                CheckBox chkMultiTurkish = new CheckBox
                {
                    Text = "Türkçe harf desteği (Ğ, Ş, Ç, İ, Ö, Ü)",
                    Location = new Point(522, 404),
                    Size = new Size(282, 22),
                    Font = UiF(8.75f, true),
                    ForeColor = UiText,
                    BackColor = UiBg,
                    Checked = (chkSoftG != null && chkSoftG.Checked)
                };
                dlg.Controls.Add(chkMultiTurkish);
                Label lblMultiCount = new Label
                {
                    Text = "",
                    Location = new Point(522, 434),
                    Size = new Size(282, 20),
                    Font = UiF(8.5f, true),
                    ForeColor = UiMuted,
                    BackColor = UiBg
                };
                Action updateMultiCount = () =>
                {
                    int lineCnt = 0;
                    foreach (string rl in txtMultiNames.Text.Replace("\r", "").Split('\n'))
                        if (rl.Trim().Length > 0) lineCnt++;
                    int selColorCnt = 0;
                    for (int k = 0; k < checkedFlags.Count; k++) if (checkedFlags[k]) selColorCnt++;
                    int jobs = Math.Max(1, lineCnt) * selColorCnt;
                    lblMultiCount.Text = string.Format("{0} satır × {1} renk = {2} sepet kalemi", Math.Max(1, lineCnt), selColorCnt, jobs);
                };
                onRowChanged = updateMultiCount;
                txtMultiNames.TextChanged += (s, e) => updateMultiCount();
                btnSelectAll.Click += (s, e) => { foreach (var ch in rowChecks) ch.Checked = true; updateMultiCount(); };
                btnDeselectAll.Click += (s, e) => { foreach (var ch in rowChecks) ch.Checked = false; updateMultiCount(); };
                btnBuildList.Click += (s, e) => updateMultiCount();
                updateMultiCount();

                dlg.Controls.AddRange(new Control[] { chkTwoColor, chkSolidContrast, chkFilterDark, lblQty, numQty, btnBuildList, pnlComboList, btnSelectAll, btnDeselectAll, btnAddSel, btnClose, lblMultiTitle, lblMultiHint, txtMultiNames, lblMultiCount });
                if (dlg.ShowDialog(this) == DialogResult.OK)
                {
                    List<string> rawLines = new List<string>();
                    foreach (string rl in txtMultiNames.Text.Replace("\r", "").Split('\n'))
                    {
                        string tr = rl.Trim();
                        if (tr.Length > 0) rawLines.Add(tr);
                    }
                    List<BasketItem> newItems = new List<BasketItem>();
                    bool useSoftG = chkMultiTurkish.Checked;
                    if (chkSoftG != null) chkSoftG.Checked = useSoftG;
                    if (rawLines.Count == 0)
                    {
                        for (int i = 0; i < checkedFlags.Count; i++)
                        {
                            if (checkedFlags[i] && i < generated.Count)
                            {
                                generated[i].Quantity = (i < rowQtyNums.Count) ? (int)rowQtyNums[i].Value : (int)numQty.Value;
                                newItems.Add(generated[i]);
                            }
                        }
                    }
                    else
                    {
                        foreach (string line in rawLines)
                        {
                            int bar = line.IndexOf('|');
                            for (int i = 0; i < checkedFlags.Count; i++)
                            {
                                if (!checkedFlags[i] || i >= generated.Count) continue;
                                var baseIt = generated[i];
                                int rowQty = (i < rowQtyNums.Count) ? (int)rowQtyNums[i].Value : (int)numQty.Value;
                                var copy = CaptureCurrentBasketItem(baseIt.IsTwoColorBody, rowQty, baseIt.Color1Hex, baseIt.Color2Hex, baseIt.Color3Hex, baseIt.ColorLabel);
                                copy.UseTurkishFix = useSoftG;
                                if (bar >= 0)
                                {
                                    string tPart = line.Substring(0, bar).Trim();
                                    string bPart = line.Substring(bar + 1).Trim();
                                    copy.Mode = (currentMode == GeneratorMode.MarkaTipi) ? GeneratorMode.MarkaTipi : GeneratorMode.IsimliKlips;
                                    copy.TopText = ProcessTextWithSoftG(tPart, useSoftG);
                                    copy.BotText = ProcessTextWithSoftG(bPart, useSoftG);
                                }
                                else
                                {
                                    copy.Mode = GeneratorMode.SiraliKlips;
                                    copy.SeqIncludeGender = false;
                                    System.Text.RegularExpressions.Match rm = System.Text.RegularExpressions.Regex.Match(line, @"^(\d{1,3})\s*-\s*(\d{1,3})$");
                                    int ra, rb;
                                    if (rm.Success && int.TryParse(rm.Groups[1].Value, out ra) && int.TryParse(rm.Groups[2].Value, out rb) && rb >= ra && rb - ra < 500)
                                    {
                                        copy.SeqStart = ra;
                                        copy.SeqEnd = rb;
                                        copy.TopText = "";
                                    }
                                    else
                                    {
                                        copy.SeqStart = 1;
                                        copy.SeqEnd = 0;
                                        copy.TopText = ProcessTextWithSoftG(line, useSoftG);
                                    }
                                }
                                newItems.Add(copy);
                            }
                        }
                    }
                    if (newItems.Count > 0)
                    {
                        if (basketItems.Count > 0)
                        {
                            HashSet<string> mergedCols = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
                            foreach (var bi in basketItems)
                            {
                                if (!string.IsNullOrEmpty(bi.Color1Hex)) mergedCols.Add(bi.Color1Hex.Trim());
                                if (!string.IsNullOrEmpty(bi.Color2Hex)) mergedCols.Add(bi.Color2Hex.Trim());
                                if ((bi.IsTwoColorBody || bi.Mode == GeneratorMode.SiraliKlips) && !string.IsNullOrEmpty(bi.Color3Hex) && !string.Equals(bi.Color3Hex.Trim(), "CROSS", StringComparison.OrdinalIgnoreCase)) mergedCols.Add(bi.Color3Hex.Trim());
                            }
                            foreach (var bi in newItems)
                            {
                                if (!string.IsNullOrEmpty(bi.Color1Hex)) mergedCols.Add(bi.Color1Hex.Trim());
                                if (!string.IsNullOrEmpty(bi.Color2Hex)) mergedCols.Add(bi.Color2Hex.Trim());
                                if ((bi.IsTwoColorBody || bi.Mode == GeneratorMode.SiraliKlips) && !string.IsNullOrEmpty(bi.Color3Hex) && !string.Equals(bi.Color3Hex.Trim(), "CROSS", StringComparison.OrdinalIgnoreCase)) mergedCols.Add(bi.Color3Hex.Trim());
                            }
                            if (mergedCols.Count > 4)
                            {
                                var ans = MessageBox.Show(this,
                                    string.Format("Sepette önceki işten kalan kalemlerle birlikte toplam {0} farklı renk oluşuyor (Snapmaker U1 en fazla 4 renk destekler).\n\nEski sepet temizlenip yalnızca bu {1} yeni kalem eklensin mi?",
                                        mergedCols.Count, newItems.Count),
                                    "Sepet Renk Sınırı", MessageBoxButtons.YesNoCancel, MessageBoxIcon.Question);
                                if (ans == DialogResult.Cancel) return;
                                if (ans == DialogResult.Yes) basketItems.Clear();
                            }
                        }
                        basketItems.AddRange(newItems);
                        RefreshBasketUi(basketItems.Count - 1);
                        SetBasketDrawer(true);
                    }
                }
            }
        }

        private static List<string> CollectBasketUniqueColors(List<BasketItem> items)
        {
            List<string> list = new List<string>();
            Action<string> add = h =>
            {
                string norm = string.IsNullOrEmpty(h) ? "#FFFFFF" : h.Trim().ToUpperInvariant();
                if (!list.Contains(norm)) list.Add(norm);
            };
            foreach (var bi in items)
            {
                add(bi.Color1Hex);
                add(bi.Color2Hex);
                if ((bi.IsTwoColorBody || bi.Mode == GeneratorMode.SiraliKlips) &&
                    !string.IsNullOrEmpty(bi.Color3Hex) &&
                    !string.Equals(bi.Color3Hex.Trim(), "CROSS", StringComparison.OrdinalIgnoreCase))
                    add(bi.Color3Hex);
            }
            return list;
        }

        private string SnapHexToSlots(string hex, Color[] slotCols, string[] slotHexes)
        {
            if (string.IsNullOrEmpty(hex)) return slotHexes[0];
            string norm = hex.Trim().ToUpperInvariant();
            if (string.Equals(norm, "CROSS", StringComparison.OrdinalIgnoreCase)) return "CROSS";
            for (int i = 0; i < slotHexes.Length; i++)
                if (string.Equals(slotHexes[i], norm, StringComparison.OrdinalIgnoreCase)) return slotHexes[i];
            try
            {
                Color c = ColorTranslator.FromHtml(norm);
                int best = 0;
                double bestD = double.MaxValue;
                for (int i = 0; i < slotCols.Length; i++)
                {
                    double dr = c.R - slotCols[i].R, dg = c.G - slotCols[i].G, db = c.B - slotCols[i].B;
                    double d = dr * dr + dg * dg + db * db;
                    if (d < bestD) { bestD = d; best = i; }
                }
                return slotHexes[best];
            }
            catch { return slotHexes[0]; }
        }

        private void BtnGenerateBasket_Click(object sender, EventArgs e)
        {
            if (basketItems.Count == 0)
            {
                MessageBox.Show("Sepet boş. Önce '+ Sepete' veya '4-Renk Kombinasyon' ile klips ekleyin.", "Uyarı", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            var uCols = CollectBasketUniqueColors(basketItems);
            if (uCols.Count > 4)
            {
                var ans = MessageBox.Show(this,
                    string.Format("Sepette {0} farklı renk tonu var:\n{1}\n\nSnapmaker U1 en fazla 4 renk destekler.\nTüm kalemler üstteki Yazıcı Slotları (E1–E4)'ndaki en yakın 4 renge eşitlenip devam edilsin mi?",
                        uCols.Count, string.Join(", ", uCols.ToArray())),
                    "4-Renk Slot Eşitleme", MessageBoxButtons.YesNo, MessageBoxIcon.Question);
                if (ans != DialogResult.Yes) return;
                bool[] sc; Color[] sCols; string[] sNames;
                LoadPrinterSlotsData(out sc, out sCols, out sNames);
                string[] sHexes = new string[4];
                for (int i = 0; i < 4; i++) sHexes[i] = ColorToHex(sCols[i]).ToUpperInvariant();
                foreach (var bi in basketItems)
                {
                    bi.Color1Hex = SnapHexToSlots(bi.Color1Hex, sCols, sHexes);
                    bi.Color2Hex = SnapHexToSlots(bi.Color2Hex, sCols, sHexes);
                    if (!string.IsNullOrEmpty(bi.Color3Hex))
                        bi.Color3Hex = SnapHexToSlots(bi.Color3Hex, sCols, sHexes);
                }
                RefreshBasketUi(lstBasket != null ? lstBasket.SelectedIndex : -1);
            }
            string bakPath = selectedBakPath;
            if (!File.Exists(bakPath))
            {
                MessageBox.Show("Şablon 3MF dosyası bulunamadı.", "Hata", MessageBoxButtons.OK, MessageBoxIcon.Error);
                return;
            }
            using (SaveFileDialog sfd = new SaveFileDialog())
            {
                sfd.Filter = "3MF Proje Dosyası (*.3mf)|*.3mf";
                sfd.Title = "Sepet 3MF Dosyasını Kaydet";
                sfd.InitialDirectory = Path.GetDirectoryName(Application.ExecutablePath);
                int totalKlips = 0;
                HashSet<string> basketHeights = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
                foreach (var it in basketItems)
                {
                    double nh = NormalizeModelHeightMm(it.ModelHeightMm);
                    basketHeights.Add((Math.Abs(nh - 4.50) < 0.05 ? "4.5" : nh.ToString("0", CultureInfo.InvariantCulture)) + "MM");
                    if (it.Mode == GeneratorMode.SiraliKlips)
                    {
                        int n;
                        if (it.SeqCustomLabels != null && it.SeqCustomLabels.Count > 0) n = it.SeqCustomLabels.Count;
                        else if (it.SeqStart > it.SeqEnd && !string.IsNullOrEmpty(it.TopText)) n = 1;
                        else n = Math.Max(1, it.SeqEnd - it.SeqStart + 1) + (it.SeqIncludeGender ? 2 : 0);
                        totalKlips += n * Math.Max(1, it.Quantity);
                    }
                    else totalKlips += Math.Max(1, it.Quantity);
                }
                string basketHTag = (basketHeights.Count == 1) ? System.Linq.Enumerable.First(basketHeights) : "Karisik";
                sfd.FileName = string.Format("Sepet_Klipsler_{0}_{1}.3mf", totalKlips, basketHTag);
                if (sfd.ShowDialog(this) != DialogResult.OK) return;

                string outPath = sfd.FileName;
                var itemsCopy = new List<BasketItem>(basketItems);
                btnGenerate.Enabled = false;
                System.Threading.ThreadPool.QueueUserWorkItem(_ =>
                {
                    bool ok = ExecuteBasketGeneration(itemsCopy, bakPath, outPath, AppendLog);
                    if (ok)
                    {
                        lastGeneratedPath = outPath;
                        List<string> parts = new List<string>();
                        for (int pi = 0; pi < Math.Min(3, itemsCopy.Count); pi++) parts.Add(itemsCopy[pi].SummaryLine());
                        string bSum = string.Format("{0} kalem: {1}{2}", itemsCopy.Count, string.Join(" ; ", parts.ToArray()), itemsCopy.Count > 3 ? " ..." : "");
                        RecordPrintHistory("Sepet", bSum, outPath, null, itemsCopy);
                    }
                    this.Invoke(new Action(() =>
                    {
                        btnGenerate.Enabled = true;
                        if (ok)
                        {
                            MessageBox.Show("Sepet 3MF başarıyla üretildi:\n" + outPath, "İşlem Tamamlandı", MessageBoxButtons.OK, MessageBoxIcon.Information);
                        }
                        else
                        {
                            ShowLogWindow();
                            MessageBox.Show("Sepet üretimi sırasında hata oluştu. Detaylar işlem günlüğünde.", "Hata", MessageBoxButtons.OK, MessageBoxIcon.Error);
                        }
                    }));
                });
            }
        }

        private static string FindOrcaCliPath()
        {
            string[] candidates = new string[] {
                @"C:\Program Files\Snapmaker_Orca\snapmaker-orca.exe",
                @"C:\Program Files\Snapmaker Orca\snapmaker-orca.exe",
                @"C:\Program Files\OrcaSlicer\orca-slicer.exe"
            };
            foreach (string c in candidates) if (File.Exists(c)) return c;
            return null;
        }

        // ==========================================
        // ÖNİZLEME PENCERESİ (İsimli, Sıralı, Marka): üretimi geçici dosyaya yapar, tabla ve parçaları 3D gösterir
        // ==========================================
        private void ShowProjectPreview(Func<string, Action<string>, bool> customJob = null, string customTitle = null, Action customGenerate = null)
        {
            Func<string, Action<string>, bool> job = customJob ?? PrepareGenerationJob();
            if (job == null) return;
            string modeName = !string.IsNullOrEmpty(customTitle) ? customTitle : (currentMode == GeneratorMode.SiraliKlips ? "Sıralı Klips" : (currentMode == GeneratorMode.MarkaTipi ? "Marka Tipi" : "İsimli Klips"));
            string tmpDir = Path.Combine(Path.GetTempPath(), "pigeon_onizleme");
            try { Directory.CreateDirectory(tmpDir); } catch { }
            string tmp = Path.Combine(tmpDir, "onizleme_" + Guid.NewGuid().ToString("N").Substring(0, 8) + ".3mf");

            const int W = 1040, H = 700;
            Form f = new Form
            {
                Text = "Önizleme: " + modeName,
                FormBorderStyle = FormBorderStyle.Sizable,
                MinimizeBox = false,
                ShowInTaskbar = false,
                StartPosition = FormStartPosition.CenterParent,
                BackColor = UiBg,
                Font = UiF(9f),
                ClientSize = new Size(W, H),
                MinimumSize = new Size(760, 520),
                KeyPreview = true
            };
            f.KeyDown += (s, e) => { if (e.KeyCode == Keys.Escape) f.Close(); };

            // Üst çubuk
            Panel top = new Panel { Dock = DockStyle.Top, Height = 64, BackColor = UiBg };
            f.Controls.Add(top);
            Label title = new Label { Text = modeName + " önizleme", Location = new Point(UiMargin, 20), AutoSize = true, Font = UiF(12f, true), ForeColor = UiText, BackColor = UiBg };
            top.Controls.Add(title);
            Panel seg = new Panel { Size = new Size(204, 36), BackColor = UiTrack };
            top.Controls.Add(seg);
            ModernButton bPlateMode = new ModernButton { Text = "Tabla", Kind = ButtonKind.Segment, Location = new Point(3, 3), Size = new Size(98, 30), Active = true };
            ModernButton bPartMode = new ModernButton { Text = "Parça", Kind = ButtonKind.Segment, Location = new Point(103, 3), Size = new Size(98, 30) };
            seg.Controls.Add(bPlateMode); seg.Controls.Add(bPartMode);
            ModernButton bPrev = UiButton(top, "‹", "", ButtonKind.Secondary, 0, 16, 32, 32);
            Label lblPlate = new Label { Text = "", Size = new Size(110, 20), TextAlign = ContentAlignment.MiddleCenter, Font = UiF(9.5f, true), ForeColor = UiText, BackColor = UiBg };
            top.Controls.Add(lblPlate);
            ModernButton bNext = UiButton(top, "›", "", ButtonKind.Secondary, 0, 16, 32, 32);

            // Alt çubuk
            Panel bottom = new Panel { Dock = DockStyle.Bottom, Height = 72, BackColor = UiBg };
            f.Controls.Add(bottom);
            Label lblInfo = new Label { Text = "", Location = new Point(UiMargin, 28), AutoSize = false, Size = new Size(560, 20), Font = UiF(9f), ForeColor = UiMuted, BackColor = UiBg, AutoEllipsis = true, UseMnemonic = false };
            bottom.Controls.Add(lblInfo);
            ModernButton bClose = UiButton(bottom, "Kapat", "", ButtonKind.Secondary, 0, 14, 96, 44);
            ModernButton bGen = UiButton(bottom, GenerateButtonText(), "", ButtonKind.Primary, 0, 14, 220, 44);
            bGen.Font = UiF(10f, true);

            // Gövde: solda parça listesi, sağda 3D
            Panel body = new Panel { Dock = DockStyle.Fill, BackColor = UiBg, Padding = new Padding(UiMargin, 0, UiMargin, 0) };
            f.Controls.Add(body);
            body.BringToFront();
            CardPanel cList = new CardPanel { Text = "Parçalar", Dock = DockStyle.Left, Width = 250 };
            body.Controls.Add(cList);
            ListBox lst = new ListBox { BorderStyle = BorderStyle.None, Font = UiF(9.5f), ForeColor = UiText, BackColor = UiCard, IntegralHeight = false, DrawMode = DrawMode.OwnerDrawFixed, ItemHeight = 28 };
            cList.Controls.Add(lst);
            Panel gap = new Panel { Dock = DockStyle.Left, Width = UiGap, BackColor = UiBg };
            body.Controls.Add(gap);
            gap.BringToFront();
            ClipViewer viewer = new ClipViewer { Dock = DockStyle.Fill, Status = "Model hazırlanıyor... (birkaç saniye sürebilir)" };
            body.Controls.Add(viewer);
            viewer.BringToFront();

            Action layout = () =>
            {
                int cw = top.ClientSize.Width;
                bNext.Location = new Point(cw - UiMargin - 32, 16);
                lblPlate.Location = new Point(bNext.Left - 4 - 110, 22);
                bPrev.Location = new Point(lblPlate.Left - 4 - 32, 16);
                seg.Location = new Point(bPrev.Left - 24 - seg.Width, 14);
                int bw = bottom.ClientSize.Width;
                bGen.Location = new Point(bw - UiMargin - bGen.Width, 14);
                bClose.Location = new Point(bGen.Left - 8 - bClose.Width, 14);
                lblInfo.Width = Math.Max(100, bClose.Left - UiMargin - 16);
                lst.SetBounds(12, 44, cList.ClientSize.Width - 24, cList.ClientSize.Height - 56);
            };
            f.Resize += (s, e) => layout();

            ProjectPreview pp = null;
            bool plateMode = true;
            int curPlate = 0, curPart = -1;
            List<int> listIdx = new List<int>();
            Dictionary<int, PreviewMesh> plateCache = new Dictionary<int, PreviewMesh>();

            Action refresh = null;
            Action<bool> showView = resetView =>
            {
                if (pp == null) return;
                if (plateMode)
                {
                    PreviewMesh pm;
                    if (!plateCache.TryGetValue(curPlate, out pm)) { pm = BuildPlatePreview(pp, curPlate, PreviewBedMm); plateCache[curPlate] = pm; }
                    viewer.DefaultYaw = 0f; viewer.DefaultPitch = 0.62f;
                    viewer.SetMesh(pm, resetView);
                    int n = 0; foreach (int p in pp.PlateOf) if (p == curPlate) n++;
                    lblInfo.Text = string.Format("Tabla {0}: {1} parça. Bir parçaya tıklayınca yakından gösterilir. Sürükle: döndür · Tekerlek: yakınlaştır · Çift tık: sıfırla", curPlate + 1, n);
                }
                else if (curPart >= 0)
                {
                    viewer.DefaultYaw = 0f; viewer.DefaultPitch = 0.32f;
                    viewer.SetMesh(pp.Meshes[curPart], resetView);
                    lblInfo.Text = string.Format("{0}  ·  Tabla {1}", pp.Names[curPart], pp.PlateOf[curPart] + 1);
                }
            };
            refresh = () =>
            {
                if (pp == null) return;
                lblPlate.Text = string.Format("Tabla {0} / {1}", curPlate + 1, pp.Plates);
                bPrev.Enabled = curPlate > 0;
                bNext.Enabled = curPlate < pp.Plates - 1;
                bPlateMode.Active = plateMode; bPartMode.Active = !plateMode;
                lst.BeginUpdate();
                lst.Items.Clear(); listIdx.Clear();
                for (int i = 0; i < pp.Meshes.Count; i++)
                {
                    if (pp.PlateOf[i] != curPlate) continue;
                    listIdx.Add(i);
                    lst.Items.Add(pp.Names[i]);
                }
                lst.EndUpdate();
                int sel = listIdx.IndexOf(curPart);
                lst.SelectedIndex = (!plateMode && sel >= 0) ? sel : -1;
            };
            lst.DrawItem += (s, e) =>
            {
                if (e.Index < 0) return;
                bool selected = (e.State & DrawItemState.Selected) != 0;
                using (Brush bg = new SolidBrush(selected ? Color.FromArgb(219, 234, 254) : UiCard)) e.Graphics.FillRectangle(bg, e.Bounds);
                int oi = listIdx[e.Index];
                PreviewMesh m = pp.Meshes[oi];
                // nesnenin iki baskın rengi
                Dictionary<int, int> cnt = new Dictionary<int, int>();
                foreach (int c in m.C) { int v; cnt.TryGetValue(c, out v); cnt[c] = v + 1; }
                List<KeyValuePair<int, int>> cs = new List<KeyValuePair<int, int>>(cnt);
                cs.Sort((a, b) => b.Value.CompareTo(a.Value));
                Rectangle chip = new Rectangle(e.Bounds.X + 4, e.Bounds.Y + 7, 22, 14);
                if (cs.Count > 0) using (Brush b1 = new SolidBrush(Color.FromArgb(cs[0].Key))) e.Graphics.FillRectangle(b1, chip.X, chip.Y, 11, 14);
                using (Brush b2 = new SolidBrush(Color.FromArgb(cs.Count > 1 ? cs[1].Key : (cs.Count > 0 ? cs[0].Key : 0)))) e.Graphics.FillRectangle(b2, chip.X + 11, chip.Y, 11, 14);
                using (Pen pen = new Pen(UiField)) e.Graphics.DrawRectangle(pen, chip);
                TextRenderer.DrawText(e.Graphics, lst.Items[e.Index].ToString(), lst.Font, new Rectangle(e.Bounds.X + 34, e.Bounds.Y, e.Bounds.Width - 36, e.Bounds.Height), UiText,
                    TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix);
            };
            lst.SelectedIndexChanged += (s, e) =>
            {
                if (pp == null || lst.SelectedIndex < 0) return;
                int oi = listIdx[lst.SelectedIndex];
                if (!plateMode && oi == curPart) return;
                curPart = oi; plateMode = false;
                bPlateMode.Active = false; bPartMode.Active = true;
                showView(true);
            };
            viewer.Picked += oi =>
            {
                if (pp == null || oi < 0) return;
                curPart = oi; plateMode = false;
                refresh(); showView(true);
            };
            bPlateMode.Click += (s, e) => { if (pp == null || plateMode) return; plateMode = true; refresh(); showView(true); };
            bPartMode.Click += (s, e) =>
            {
                if (pp == null || !plateMode) return;
                if (curPart < 0 || pp.PlateOf[curPart] != curPlate) curPart = listIdx.Count > 0 ? listIdx[0] : -1;
                if (curPart < 0) return;
                plateMode = false; refresh(); showView(true);
            };
            bPrev.Click += (s, e) => { if (pp != null && curPlate > 0) { curPlate--; if (!plateMode) curPart = -1; plateMode = true; refresh(); showView(true); } };
            bNext.Click += (s, e) => { if (pp != null && curPlate < pp.Plates - 1) { curPlate++; if (!plateMode) curPart = -1; plateMode = true; refresh(); showView(true); } };
            bClose.Click += (s, e) => f.Close();
            bool generateAfter = false;
            bGen.Click += (s, e) => { generateAfter = true; f.Close(); };
            bPrev.Enabled = bNext.Enabled = false;

            f.Shown += (s, e) =>
            {
                layout();
                System.Threading.ThreadPool.QueueUserWorkItem(_ =>
                {
                    ProjectPreview res = null;
                    string err = null;
                    try
                    {
                        if (!job(tmp, null)) err = "Model üretilemedi. Ayrıntılar işlem günlüğünde (generator.log).";
                        else res = LoadProjectPreview(tmp);
                    }
                    catch (Exception ex) { err = ex.Message; }
                    finally
                    {
                        try
                        {
                            foreach (string fp in Directory.GetFiles(tmpDir, Path.GetFileNameWithoutExtension(tmp) + "*")) File.Delete(fp);
                        }
                        catch { }
                    }
                    try
                    {
                        f.BeginInvoke(new Action(() =>
                        {
                            if (f.IsDisposed) return;
                            if (err != null) { viewer.Status = "Önizleme hatası: " + err; return; }
                            pp = res;
                            viewer.Status = "";
                            refresh();
                            showView(true);
                        }));
                    }
                    catch { }
                });
            };
            f.ShowDialog(this);
            f.Dispose();
            if (generateAfter) { if (customGenerate != null) customGenerate(); else BtnGenerate_Click(this, EventArgs.Empty); }
        }

        /// <summary>Ana penceredeki ayarları okur ve doğrular; verilen çıktı yoluna üretimi yapan işi döndürür (hata varsa null).</summary>
        private Func<string, Action<string>, bool> PrepareGenerationJob()
        {
            string bakPath = selectedBakPath;
            if (currentMode == GeneratorMode.MarkaTipi && (string.IsNullOrEmpty(bakPath) || !File.Exists(bakPath) || Path.GetFileName(bakPath).IndexOf("BOS_KLIPS", StringComparison.OrdinalIgnoreCase) >= 0))
                bakPath = GetDefaultBakPath("MARKA_TIPI.3mf.bak");
            else if (currentMode != GeneratorMode.MarkaTipi && (string.IsNullOrEmpty(bakPath) || !File.Exists(bakPath) || Path.GetFileName(bakPath).IndexOf("MARKA_TIPI", StringComparison.OrdinalIgnoreCase) >= 0))
                bakPath = GetDefaultBakPath("BOS_KLIPS_9MM.3mf.bak");
            if (!File.Exists(bakPath))
            {
                MessageBox.Show(string.Format("Şablon dosya bulunamadı:\n{0}", bakPath), "Hata", MessageBoxButtons.OK, MessageBoxIcon.Error);
                return null;
            }
            if (!CheckColorLimitOrWarn()) return null;

            double modelHeightMm = GetSelectedModelHeightMm();
            bool isDualPlate = modelHeightMm > 5.0;
            double emboss = (double)numEmboss.Value;
            double embed = (double)numEmbed.Value;
            if (numChamfer != null) PigeonRingGenerator.DefaultOverhangChamferDeg = (double)numChamfer.Value;
            string material = cmbMaterial.SelectedItem != null ? cmbMaterial.SelectedItem.ToString() : "PLA";
            string flatBgHex = ColorToHex(flatBgColor);
            string flatTextHex = ColorToHex(flatTextColor);
            string dualBotHex = ColorToHex(dualBotColor);
            string dualTopHex = ColorToHex(dualTopColor);
            string dualTextHex = isDualTextCross ? "CROSS" : ColorToHex(dualTextColor);
            string speed = (rbSpeedSlow != null && rbSpeedSlow.Checked) ? "slow" : "fast";
            bool autoSpreadSeq = chkAutoSpreadSeq != null && chkAutoSpreadSeq.Checked;
            bool autoSpreadTop = chkAutoSpreadTop != null && chkAutoSpreadTop.Checked;
            bool autoSpreadBot = chkAutoSpreadBot != null && chkAutoSpreadBot.Checked;
            bool isMarka = (currentMode == GeneratorMode.MarkaTipi);

            if (currentMode == GeneratorMode.SiraliKlips)
            {
                int sNum = (int)numSeqStart.Value;
                int eNum = (int)numSeqEnd.Value;
                if (eNum < sNum) eNum = sNum;
                bool incGen = chkIncludeGender.Checked;
                string fontSeq = cmbSeqFont != null && cmbSeqFont.SelectedItem != null ? cmbSeqFont.SelectedItem.ToString() : "Trebuchet MS";
                double seqH = Math.Min(modelHeightMm, (double)numSeqHeight.Value);
                double seqStr = (double)numSeqStretch.Value;
                double seqG = (double)numSeqGap.Value;
                double seqW = (double)numSeqWidth.Value;
                double seqLH = GetSelectedLayerHeight();
                var customSeq = ParseSeqCustomLabels();
                bool noBrimPrep = (chkNoBrim != null && chkNoBrim.Checked);
                return (outPath, log) => ExecuteSequentialGeneration(bakPath, outPath, sNum, eNum, incGen, seqH, emboss, embed,
                    fontSeq, seqG, seqW, log, material, dualBotHex, dualTopHex, dualTextHex, seqStr, speed, seqLH, autoSpreadSeq, customSeq,
                    modelHeightMm, flatBgHex, flatTextHex, dualTextHex, noBrimPrep);
            }

            bool useSoftG = (chkSoftG != null && chkSoftG.Checked);
            string topText = ProcessTextWithSoftG(txtTopText.Text.Trim(), useSoftG);
            string botText = ProcessTextWithSoftG(txtBotText.Text.Trim(), useSoftG);
            if (string.IsNullOrEmpty(topText) || (isDualPlate && string.IsNullOrEmpty(botText)))
            {
                MessageBox.Show(isDualPlate ? "Lütfen üst ve alt yazı alanlarını boş bırakmayınız." : "Lütfen yazı alanını boş bırakmayınız.", "Uyarı", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return null;
            }
            string fontTop = cmbFontTop.SelectedItem != null ? cmbFontTop.SelectedItem.ToString() : "Trebuchet MS";
            string fontBot = cmbFontBot.SelectedItem != null ? cmbFontBot.SelectedItem.ToString() : "Trebuchet MS";
            double textHTop = (double)numTextHeightTop.Value;
            double textHBot = (double)numTextHeightBot.Value;
            double gapTop = (double)numCharGapTop.Value;
            double gapBot = (double)numCharGapBot.Value;
            double scaleTop = (double)numWidthScaleTop.Value;
            double scaleBot = (double)numWidthScaleBot.Value;
            double stretchTop = numStretchTop != null ? (double)numStretchTop.Value : 100.0;
            double stretchBot = numStretchBot != null ? (double)numStretchBot.Value : 100.0;
            double mainLH = GetSelectedLayerHeight();
            bool noBrimMainPrep = (chkNoBrim != null && chkNoBrim.Checked);
            return (outPath, log) => ExecuteGeneration(topText, botText, bakPath, outPath, emboss, embed, fontTop, fontBot,
                textHTop, textHBot, gapTop, gapBot, scaleTop, scaleBot, log, material, dualBotHex, dualTopHex,
                stretchTop, stretchBot, isMarka, speed, useSoftG, autoSpreadTop, autoSpreadBot,
                modelHeightMm, flatBgHex, flatTextHex, dualTextHex, noBrimMainPrep, mainLH);
        }

        private void BtnGenerate_Click(object sender, EventArgs e)
        {
            string bakPath = selectedBakPath;
            if (currentMode == GeneratorMode.MarkaTipi && (string.IsNullOrEmpty(bakPath) || !File.Exists(bakPath) || Path.GetFileName(bakPath).IndexOf("BOS_KLIPS", StringComparison.OrdinalIgnoreCase) >= 0))
                bakPath = GetDefaultBakPath("MARKA_TIPI.3mf.bak");
            else if (currentMode != GeneratorMode.MarkaTipi && (string.IsNullOrEmpty(bakPath) || !File.Exists(bakPath) || Path.GetFileName(bakPath).IndexOf("MARKA_TIPI", StringComparison.OrdinalIgnoreCase) >= 0))
                bakPath = GetDefaultBakPath("BOS_KLIPS_9MM.3mf.bak");
            if (!File.Exists(bakPath))
            {
                MessageBox.Show(string.Format("Şablon dosya bulunamadı:\n{0}", bakPath), "Hata", MessageBoxButtons.OK, MessageBoxIcon.Error);
                return;
            }
            if (!CheckColorLimitOrWarn()) return;

            double modelHeightMm = GetSelectedModelHeightMm();
            bool isDualPlate = modelHeightMm > 5.0;

            string exeDir = Path.GetDirectoryName(Application.ExecutablePath);
            if (string.IsNullOrEmpty(exeDir)) exeDir = AppDomain.CurrentDomain.BaseDirectory;
            string tplDirNorm = "";
            try { tplDirNorm = Path.GetFullPath(GetTemplatesDir()).TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar); } catch { }
            string bakDirNorm = "";
            try { bakDirNorm = Path.GetFullPath(Path.GetDirectoryName(bakPath) ?? "").TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar); } catch { }
            bool usingInternalTemplate = string.IsNullOrEmpty(bakDirNorm) || !Directory.Exists(bakDirNorm) ||
                string.Equals(bakDirNorm, tplDirNorm, StringComparison.OrdinalIgnoreCase);
            string baseDir = usingInternalTemplate ? exeDir : bakDirNorm;
            double emboss = (double)numEmboss.Value;
            double embed = (double)numEmbed.Value;
            if (numChamfer != null) PigeonRingGenerator.DefaultOverhangChamferDeg = (double)numChamfer.Value;
            string material = cmbMaterial.SelectedItem != null ? cmbMaterial.SelectedItem.ToString() : "PLA";
            string flatBgHex = ColorToHex(flatBgColor);
            string flatTextHex = ColorToHex(flatTextColor);
            string dualBotHex = ColorToHex(dualBotColor);
            string dualTopHex = ColorToHex(dualTopColor);
            string dualTextHex = isDualTextCross ? "CROSS" : ColorToHex(dualTextColor);

            string defaultFileName = "";
            bool isMarka = (currentMode == GeneratorMode.MarkaTipi);
            string hTag = (Math.Abs(modelHeightMm - 4.50) < 0.05 ? "4.5" : modelHeightMm.ToString("0", CultureInfo.InvariantCulture)) + "MM";

            if (currentMode == GeneratorMode.SiraliKlips)
            {
                int sNum = (int)numSeqStart.Value;
                int eNum = (int)numSeqEnd.Value;
                if (eNum < sNum) eNum = sNum;
                bool incGen = chkIncludeGender.Checked;
                var customSeqFn = ParseSeqCustomLabels();
                defaultFileName = customSeqFn.Count > 0
                    ? string.Format("SIRALI TEKİL {0} {1}.3mf", MakeSafeFileName(string.Join("_", customSeqFn)), hTag)
                    : string.Format("{0:D2}-{1:D2} SIRALI KLİPS {2}{3}.3mf", sNum, eNum, hTag, incGen ? " DİŞİ ERKEK" : "");
            }
            else
            {
                string topText = txtTopText.Text.Trim();
                string botText = txtBotText.Text.Trim();

                bool useSoftG = (chkSoftG != null && chkSoftG.Checked);
                topText = ProcessTextWithSoftG(topText, useSoftG);
                botText = ProcessTextWithSoftG(botText, useSoftG);

                if (string.IsNullOrEmpty(topText) || (isDualPlate && string.IsNullOrEmpty(botText)))
                {
                    MessageBox.Show(isDualPlate ? "Lütfen üst ve alt yazı alanlarını boş bırakmayınız." : "Lütfen yazı alanını boş bırakmayınız.", "Uyarı", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                    return;
                }

                string safeName = MakeSafeFileName(topText);
                if (isMarka)
                    defaultFileName = string.Format("{0} Marka Tipi {1}.3mf", safeName, hTag);
                else
                    defaultFileName = string.Format("{0} Klips {1}.3mf", safeName, hTag);
            }

            // Dosya ismi ve kayıt yeri seçimi ekranı (SaveFileDialog)
            string outPath = "";
            using (SaveFileDialog sfd = new SaveFileDialog())
            {
                sfd.Title = isMarka ? "Marka Tipi 3MF Dosyasını Kaydet" : 
                    (currentMode == GeneratorMode.SiraliKlips ? "Sıralı Klips 3MF Dosyasını Kaydet" : "İsimli Klips 3MF Dosyasını Kaydet");
                sfd.Filter = "3MF Proje Dosyası (*.3mf)|*.3mf|Tüm Dosyalar (*.*)|*.*";
                sfd.DefaultExt = "3mf";
                sfd.AddExtension = true;
                string fallbackExeDir = Path.GetDirectoryName(Application.ExecutablePath);
                if (string.IsNullOrEmpty(fallbackExeDir)) fallbackExeDir = AppDomain.CurrentDomain.BaseDirectory;
                sfd.InitialDirectory = Directory.Exists(baseDir) ? baseDir : fallbackExeDir;
                sfd.FileName = defaultFileName;

                if (sfd.ShowDialog(this) != DialogResult.OK)
                {
                    return; // Kullanıcı iptal etti, hiçbir dosya oluşturulmaz veya ezilmez
                }
                outPath = sfd.FileName;
            }

            string chosenSafeName = Path.GetFileNameWithoutExtension(outPath);
            string chosenSpeedProfile = (rbSpeedSlow != null && rbSpeedSlow.Checked) ? "slow" : "fast";

            btnGenerate.Enabled = false;
            btnGenerate.Text = "Oluşturuluyor...";
            txtLog.Clear();
            SetLogDrawer(true);

            if (currentMode == GeneratorMode.SiraliKlips)
            {
                int sNum = (int)numSeqStart.Value;
                int eNum = (int)numSeqEnd.Value;
                if (eNum < sNum) eNum = sNum;
                bool incGen = chkIncludeGender.Checked;
                string fontSeq = cmbSeqFont != null && cmbSeqFont.SelectedItem != null ? cmbSeqFont.SelectedItem.ToString() : "Trebuchet MS";
                double seqH = Math.Min(modelHeightMm, (double)numSeqHeight.Value);
                double seqStr = (double)numSeqStretch.Value;
                double seqG = (double)numSeqGap.Value;
                double seqW = (double)numSeqWidth.Value;
                double seqLH = GetSelectedLayerHeight();

                bool autoSpread = (chkAutoSpreadSeq != null && chkAutoSpreadSeq.Checked);
                var customSeqGen = ParseSeqCustomLabels();
                RingConfig seqHistCfg = GetCurrentConfig();
                bool noBrimSeq = (chkNoBrim != null && chkNoBrim.Checked);
                System.Threading.ThreadPool.QueueUserWorkItem(_ =>
                {
                    bool success = ExecuteSequentialGeneration(bakPath, outPath, sNum, eNum, incGen, seqH, emboss, embed,
                        fontSeq, seqG, seqW, AppendLog, material, dualBotHex, dualTopHex, dualTextHex, seqStr, chosenSpeedProfile, seqLH, autoSpread, customSeqGen,
                        modelHeightMm, flatBgHex, flatTextHex, dualTextHex, noBrimSeq);

                    if (success)
                    {
                        lastGeneratedPath = outPath;
                        SaveLastSettings();
                        string seqSum = (customSeqGen != null && customSeqGen.Count > 0)
                            ? string.Join(", ", customSeqGen.ToArray())
                            : string.Format("{0:D2}..{1:D2}{2}", sNum, eNum, incGen ? " (+D/E)" : "");
                        RecordPrintHistory("Sıralı", seqSum, outPath, seqHistCfg, null);
                    }

                    this.Invoke(new Action(() =>
                    {
                        btnGenerate.Enabled = true;
                        btnGenerate.Text = GenerateButtonText();

                        if (success)
                        {
                            MessageBox.Show(string.Format("'{0}' projesi başarıyla üretildi!\n\nYükseklik: {1:0.##} mm ({2})\nAyar Raporu: {3}_bilgi.txt\nKonum: {4}", 
                                Path.GetFileName(outPath), modelHeightMm, isDualPlate ? "2 Tabla: Düz + Çift Şerit" : "Tek Tabla: Düz Renk", chosenSafeName, outPath),
                                "İşlem Tamamlandı", MessageBoxButtons.OK, MessageBoxIcon.Information);
                        }
                        else
                        {
                            ShowLogWindow();
                            MessageBox.Show("Üretim sırasında bir hata meydana geldi. Detayları işlem günlüğünden inceleyebilirsiniz.",
                                "Hata", MessageBoxButtons.OK, MessageBoxIcon.Error);
                        }
                    }));
                });
            }
            else
            {
                string topText = txtTopText.Text.Trim();
                string botText = txtBotText.Text.Trim();

                bool useSoftG = (chkSoftG != null && chkSoftG.Checked);
                topText = ProcessTextWithSoftG(topText, useSoftG);
                botText = ProcessTextWithSoftG(botText, useSoftG);

                string fontTop = cmbFontTop.SelectedItem != null ? cmbFontTop.SelectedItem.ToString() : "Trebuchet MS";
                string fontBot = cmbFontBot.SelectedItem != null ? cmbFontBot.SelectedItem.ToString() : "Trebuchet MS";
                double textHTop = (double)numTextHeightTop.Value;
                double textHBot = (double)numTextHeightBot.Value;
                double gapTop = (double)numCharGapTop.Value;
                double gapBot = (double)numCharGapBot.Value;
                double scaleTop = (double)numWidthScaleTop.Value;
                double scaleBot = (double)numWidthScaleBot.Value;
                double stretchTop = numStretchTop != null ? (double)numStretchTop.Value : 100.0;
                double stretchBot = numStretchBot != null ? (double)numStretchBot.Value : 100.0;

                bool autoSpreadTop = (chkAutoSpreadTop != null && chkAutoSpreadTop.Checked);
                bool autoSpreadBot = (chkAutoSpreadBot != null && chkAutoSpreadBot.Checked);
                RingConfig mainHistCfg = GetCurrentConfig();
                bool noBrimMain = (chkNoBrim != null && chkNoBrim.Checked);
                double mainLayerH = GetSelectedLayerHeight();
                System.Threading.ThreadPool.QueueUserWorkItem(_ =>
                {
                    bool success = ExecuteGeneration(topText, botText, bakPath, outPath, emboss, embed, fontTop, fontBot, 
                        textHTop, textHBot, gapTop, gapBot, scaleTop, scaleBot, AppendLog, material, dualBotHex, dualTopHex,
                        stretchTop, stretchBot, isMarka, chosenSpeedProfile, useSoftG, autoSpreadTop, autoSpreadBot,
                        modelHeightMm, flatBgHex, flatTextHex, dualTextHex, noBrimMain, mainLayerH);

                    if (success)
                    {
                        lastGeneratedPath = outPath;
                        SaveLastSettings();
                        string sum = string.IsNullOrEmpty(botText) ? topText : (topText + " | " + botText);
                        RecordPrintHistory(isMarka ? "Marka" : "İsimli", sum, outPath, mainHistCfg, null);
                    }

                    this.Invoke(new Action(() =>
                    {
                        btnGenerate.Enabled = true;
                        btnGenerate.Text = GenerateButtonText();

                        if (success)
                        {
                            MessageBox.Show(string.Format("'{0}' dosyası başarıyla üretildi!\n\nAyar Raporu: {1}_bilgi.txt\nKonum: {2}\n\nOrcaSlicer veya dilimleyicinizde doğrudan açabilirsiniz.", 
                                Path.GetFileName(outPath), chosenSafeName, outPath),
                                "İşlem Tamamlandı", MessageBoxButtons.OK, MessageBoxIcon.Information);
                        }
                        else
                        {
                            ShowLogWindow();
                            MessageBox.Show("Üretim sırasında bir hata meydana geldi. Detayları işlem günlüğünden inceleyebilirsiniz.",
                                "Hata", MessageBoxButtons.OK, MessageBoxIcon.Error);
                        }
                    }));
                });
            }
        }

        private class PrintHistoryEntry
        {
            public string Date = "";
            public string ModeTag = "";
            public string Summary = "";
            public string Material = "PLA";
            public string Color1Hex = "#18181B";
            public string Color2Hex = "#FFFFFF";
            public string OutputPath = "";
            public string ConfigJson = "";
            public string BasketData = "";
        }

        private static readonly object historyLock = new object();

        private static string GetHistoryFilePath()
        {
            return Path.Combine(GetUserSettingsDir(), "print_history.txt");
        }

        private static string ToB64(string s)
        {
            if (string.IsNullOrEmpty(s)) return "";
            return Convert.ToBase64String(Encoding.UTF8.GetBytes(s));
        }

        private static string FromB64(string b64)
        {
            if (string.IsNullOrEmpty(b64)) return "";
            try { return Encoding.UTF8.GetString(Convert.FromBase64String(b64)); } catch { return ""; }
        }

        public static string SerializeBasketItems(List<BasketItem> items)
        {
            if (items == null || items.Count == 0) return "";
            List<string> rows = new List<string>();
            foreach (var it in items)
            {
                string cLabels = (it.SeqCustomLabels != null && it.SeqCustomLabels.Count > 0) ? string.Join(",", it.SeqCustomLabels.ToArray()) : "";
                string[] cols = new string[] {
                    ((int)it.Mode).ToString(),
                    it.IsTwoColorBody ? "1" : "0",
                    ToB64(it.TopText), ToB64(it.BotText),
                    ToB64(it.FontTop), ToB64(it.FontBot),
                    it.TextHeightTop.ToString("F2", CultureInfo.InvariantCulture),
                    it.TextHeightBot.ToString("F2", CultureInfo.InvariantCulture),
                    it.CharGapTop.ToString("F2", CultureInfo.InvariantCulture),
                    it.CharGapBot.ToString("F2", CultureInfo.InvariantCulture),
                    it.BoldnessTop.ToString("F2", CultureInfo.InvariantCulture),
                    it.BoldnessBot.ToString("F2", CultureInfo.InvariantCulture),
                    it.StretchTop.ToString("F1", CultureInfo.InvariantCulture),
                    it.StretchBot.ToString("F1", CultureInfo.InvariantCulture),
                    it.UseTurkishFix ? "1" : "0",
                    it.AutoSpread ? "1" : "0",
                    it.SeqStart.ToString(), it.SeqEnd.ToString(),
                    it.SeqIncludeGender ? "1" : "0",
                    ToB64(cLabels),
                    ToB64(it.SeqFont),
                    it.SeqHeight.ToString("F2", CultureInfo.InvariantCulture),
                    it.SeqGap.ToString("F2", CultureInfo.InvariantCulture),
                    it.SeqBoldness.ToString("F2", CultureInfo.InvariantCulture),
                    it.SeqStretch.ToString("F1", CultureInfo.InvariantCulture),
                    it.EmbossMm.ToString("F2", CultureInfo.InvariantCulture),
                    it.EmbedMm.ToString("F2", CultureInfo.InvariantCulture),
                    it.ChamferDeg.ToString("F1", CultureInfo.InvariantCulture),
                    ToB64(it.Material), ToB64(it.SpeedProfile),
                    it.Color1Hex, it.Color2Hex, it.Color3Hex,
                    ToB64(it.ColorLabel),
                    it.Quantity.ToString(),
                    it.LayerHeight.ToString("F2", CultureInfo.InvariantCulture),
                    it.NoBrim ? "1" : "0",
                    NormalizeModelHeightMm(it.ModelHeightMm).ToString("F2", CultureInfo.InvariantCulture)
                };
                rows.Add(string.Join("|", cols));
            }
            return string.Join(";;", rows.ToArray());
        }

        public static List<BasketItem> DeserializeBasketItems(string data)
        {
            List<BasketItem> list = new List<BasketItem>();
            if (string.IsNullOrEmpty(data)) return list;
            foreach (string row in data.Split(new string[] { ";;" }, StringSplitOptions.RemoveEmptyEntries))
            {
                string[] c = row.Split('|');
                if (c.Length < 35) continue;
                try
                {
                    BasketItem it = new BasketItem();
                    int mInt; if (int.TryParse(c[0], out mInt)) it.Mode = (GeneratorMode)mInt;
                    it.IsTwoColorBody = (c[1] == "1");
                    it.TopText = FromB64(c[2]);
                    it.BotText = FromB64(c[3]);
                    it.FontTop = FromB64(c[4]);
                    it.FontBot = FromB64(c[5]);
                    double d;
                    if (double.TryParse(c[6], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.TextHeightTop = d;
                    if (double.TryParse(c[7], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.TextHeightBot = d;
                    if (double.TryParse(c[8], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.CharGapTop = d;
                    if (double.TryParse(c[9], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.CharGapBot = d;
                    if (double.TryParse(c[10], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.BoldnessTop = d;
                    if (double.TryParse(c[11], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.BoldnessBot = d;
                    if (double.TryParse(c[12], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.StretchTop = d;
                    if (double.TryParse(c[13], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.StretchBot = d;
                    it.UseTurkishFix = (c[14] == "1");
                    it.AutoSpread = (c[15] == "1");
                    int iv;
                    if (int.TryParse(c[16], out iv)) it.SeqStart = iv;
                    if (int.TryParse(c[17], out iv)) it.SeqEnd = iv;
                    it.SeqIncludeGender = (c[18] == "1");
                    string cl = FromB64(c[19]);
                    if (!string.IsNullOrEmpty(cl)) it.SeqCustomLabels = new List<string>(cl.Split(','));
                    it.SeqFont = FromB64(c[20]);
                    if (double.TryParse(c[21], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.SeqHeight = d;
                    if (double.TryParse(c[22], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.SeqGap = d;
                    if (double.TryParse(c[23], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.SeqBoldness = d;
                    if (double.TryParse(c[24], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.SeqStretch = d;
                    if (double.TryParse(c[25], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.EmbossMm = d;
                    if (double.TryParse(c[26], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.EmbedMm = d;
                    if (double.TryParse(c[27], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.ChamferDeg = d;
                    it.Material = FromB64(c[28]);
                    it.SpeedProfile = FromB64(c[29]);
                    it.Color1Hex = c[30];
                    it.Color2Hex = c[31];
                    it.Color3Hex = c[32];
                    it.ColorLabel = FromB64(c[33]);
                    if (int.TryParse(c[34], out iv)) it.Quantity = Math.Max(1, iv);
                    if (c.Length > 35 && double.TryParse(c[35], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.LayerHeight = d;
                    else if (string.Equals(it.Material, "PETG HIZLI", StringComparison.OrdinalIgnoreCase)) it.LayerHeight = 0.16;
                    if (c.Length > 36) it.NoBrim = (c[36] == "1");
                    if (c.Length > 37 && double.TryParse(c[37], NumberStyles.Any, CultureInfo.InvariantCulture, out d)) it.ModelHeightMm = NormalizeModelHeightMm(d);
                    list.Add(it);
                }
                catch { }
            }
            return list;
        }

        private static List<PrintHistoryEntry> LoadPrintHistory()
        {
            List<PrintHistoryEntry> list = new List<PrintHistoryEntry>();
            lock (historyLock)
            {
                try
                {
                    string path = GetHistoryFilePath();
                    if (!File.Exists(path)) return list;
                    foreach (string line in File.ReadAllLines(path, Encoding.UTF8))
                    {
                        if (string.IsNullOrEmpty(line)) continue;
                        string[] p = line.Split('\t');
                        if (p.Length < 9) continue;
                        PrintHistoryEntry e = new PrintHistoryEntry();
                        e.Date = p[0];
                        e.ModeTag = p[1];
                        e.Summary = FromB64(p[2]);
                        e.Material = p[3];
                        e.Color1Hex = p[4];
                        e.Color2Hex = p[5];
                        e.OutputPath = FromB64(p[6]);
                        e.ConfigJson = FromB64(p[7]);
                        e.BasketData = FromB64(p[8]);
                        list.Add(e);
                    }
                }
                catch { }
            }
            return list;
        }

        private static void SavePrintHistory(List<PrintHistoryEntry> list)
        {
            lock (historyLock)
            {
                try
                {
                    string dir = GetUserSettingsDir();
                    if (!Directory.Exists(dir)) Directory.CreateDirectory(dir);
                    List<string> lines = new List<string>();
                    int maxKeep = Math.Min(300, list.Count);
                    for (int i = 0; i < maxKeep; i++)
                    {
                        var e = list[i];
                        lines.Add(string.Join("\t", new string[] {
                            e.Date, e.ModeTag, ToB64(e.Summary), e.Material,
                            e.Color1Hex, e.Color2Hex, ToB64(e.OutputPath), ToB64(e.ConfigJson), ToB64(e.BasketData)
                        }));
                    }
                    File.WriteAllLines(GetHistoryFilePath(), lines.ToArray(), Encoding.UTF8);
                }
                catch { }
            }
        }

        private static void RecordPrintHistory(string modeTag, string summary, string outPath, RingConfig cfg, List<BasketItem> basket)
        {
            try
            {
                PrintHistoryEntry entry = new PrintHistoryEntry();
                entry.Date = DateTime.Now.ToString("yyyy-MM-dd HH:mm");
                entry.ModeTag = modeTag;
                entry.Summary = summary ?? "";
                entry.OutputPath = outPath ?? "";
                if (cfg != null)
                {
                    entry.Material = cfg.Material ?? "PLA";
                    entry.Color1Hex = !string.IsNullOrEmpty(cfg.FlatBgColorHex) ? cfg.FlatBgColorHex : cfg.Color1Hex;
                    entry.Color2Hex = !string.IsNullOrEmpty(cfg.FlatTextColorHex) ? cfg.FlatTextColorHex : cfg.Color2Hex;
                    entry.ConfigJson = cfg.ToJson();
                }
                else if (basket != null && basket.Count > 0)
                {
                    entry.Material = basket[0].Material ?? "PLA";
                    entry.Color1Hex = basket[0].Color1Hex;
                    entry.Color2Hex = basket[0].Color2Hex;
                    entry.BasketData = SerializeBasketItems(basket);
                }
                var list = LoadPrintHistory();
                list.Insert(0, entry);
                SavePrintHistory(list);
            }
            catch { }
        }

        private static BasketItem BasketItemFromConfig(RingConfig cfg)
        {
            BasketItem it = new BasketItem();
            it.Mode = cfg.Mode;
            it.ModelHeightMm = NormalizeModelHeightMm(cfg.ModelHeightMm);
            it.IsTwoColorBody = (it.ModelHeightMm >= 7.5);
            it.TopText = cfg.TopText ?? "";
            it.BotText = cfg.BotText ?? "";
            it.FontTop = cfg.FontTop ?? "Trebuchet MS";
            it.FontBot = cfg.FontBot ?? "Trebuchet MS";
            it.TextHeightTop = cfg.TextHeightTopMm;
            it.TextHeightBot = cfg.TextHeightBotMm;
            it.CharGapTop = cfg.CharGapTopMm;
            it.CharGapBot = cfg.CharGapBotMm;
            it.BoldnessTop = cfg.WidthScaleTop;
            it.BoldnessBot = cfg.WidthScaleBot;
            it.StretchTop = cfg.StretchTop;
            it.StretchBot = cfg.StretchBot;
            it.UseTurkishFix = cfg.UseSoftG;
            it.SeqStart = cfg.StartNum;
            it.SeqEnd = cfg.EndNum;
            it.SeqIncludeGender = cfg.IncludeGender;
            it.SeqFont = cfg.SeqFont ?? "Trebuchet MS";
            it.SeqHeight = cfg.SeqTextHeightMm;
            it.SeqGap = cfg.SeqCharGapMm;
            it.SeqBoldness = cfg.SeqWidthScale;
            it.SeqStretch = cfg.SeqStretch;
            it.EmbossMm = cfg.EmbossMm;
            it.EmbedMm = cfg.EmbedMm;
            it.ChamferDeg = cfg.OverhangChamferDeg;
            it.Material = cfg.Material ?? "PLA";
            it.SpeedProfile = cfg.SpeedProfile ?? "fast";
            it.NoBrim = cfg.NoBrim;
            it.LayerHeight = cfg.SeqLayerHeight;
            it.Color1Hex = it.IsTwoColorBody ? cfg.DualBotColorHex : cfg.FlatBgColorHex;
            it.Color2Hex = it.IsTwoColorBody ? cfg.DualTopColorHex : cfg.FlatTextColorHex;
            it.Color3Hex = cfg.DualTextColorHex;
            it.ColorLabel = (it.Color1Hex + " / " + it.Color2Hex);
            it.Quantity = 1;
            return it;
        }

        private int ScanFolderIntoHistory(string folder, List<PrintHistoryEntry> history)
        {
            if (string.IsNullOrEmpty(folder) || !Directory.Exists(folder)) return 0;
            int added = 0;
            HashSet<string> existingPaths = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            foreach (var h in history) if (!string.IsNullOrEmpty(h.OutputPath)) existingPaths.Add(h.OutputPath);

            string[] files = Directory.GetFiles(folder, "*.3mf", SearchOption.TopDirectoryOnly);
            Array.Sort(files, (a, b) => File.GetLastWriteTime(b).CompareTo(File.GetLastWriteTime(a)));
            foreach (string f in files)
            {
                if (existingPaths.Contains(f)) continue;
                RingConfig cfg = RingConfig.LoadFrom3mf(f);
                if (cfg == null) continue;
                PrintHistoryEntry entry = new PrintHistoryEntry();
                entry.Date = File.GetLastWriteTime(f).ToString("yyyy-MM-dd HH:mm");
                entry.ModeTag = (cfg.Mode == GeneratorMode.SiraliKlips) ? "Sıralı" : ((cfg.Mode == GeneratorMode.MarkaTipi) ? "Marka" : "İsimli");
                entry.Summary = (cfg.Mode == GeneratorMode.SiraliKlips)
                    ? string.Format("{0:D2}..{1:D2}{2}", cfg.StartNum, cfg.EndNum, cfg.IncludeGender ? " (+D/E)" : "")
                    : (string.IsNullOrEmpty(cfg.BotText) ? cfg.TopText : (cfg.TopText + " | " + cfg.BotText));
                entry.Material = cfg.Material ?? "PLA";
                entry.Color1Hex = !string.IsNullOrEmpty(cfg.FlatBgColorHex) ? cfg.FlatBgColorHex : cfg.Color1Hex;
                entry.Color2Hex = !string.IsNullOrEmpty(cfg.FlatTextColorHex) ? cfg.FlatTextColorHex : cfg.Color2Hex;
                entry.OutputPath = f;
                entry.ConfigJson = cfg.ToJson();
                history.Add(entry);
                existingPaths.Add(f);
                added++;
            }
            if (added > 0) SavePrintHistory(history);
            return added;
        }

        private void ShowPrintHistoryDialog()
        {
            List<PrintHistoryEntry> allHistory = LoadPrintHistory();
            if (!File.Exists(GetHistoryFilePath()))
            {
                ScanFolderIntoHistory(Path.GetDirectoryName(Application.ExecutablePath), allHistory);
            }

            using (Form dlg = new Form())
            {
                dlg.Text = "Eskiden Basılan Klipsler (Baskı Geçmişi)";
                dlg.ClientSize = new Size(860, 540);
                dlg.FormBorderStyle = FormBorderStyle.FixedDialog;
                dlg.StartPosition = FormStartPosition.CenterParent;
                dlg.MaximizeBox = false; dlg.MinimizeBox = false;
                dlg.BackColor = UiBg;

                Label lblSearch = new Label { Text = "Ara:", Location = new Point(16, 18), Size = new Size(34, 20), Font = UiF(9f, true), ForeColor = UiText };
                TextBox txtSearch = new TextBox { Location = new Point(54, 15), Size = new Size(560, 26), Font = UiF(9.5f) };
                Button btnScan = new Button { Text = "Klasörden Tara (.3mf)", Location = new Point(624, 13), Size = new Size(220, 30), Font = UiF(8.75f, true) };

                ListBox lst = new ListBox
                {
                    Location = new Point(16, 52),
                    Size = new Size(828, 424),
                    DrawMode = DrawMode.OwnerDrawFixed,
                    ItemHeight = 46,
                    IntegralHeight = false,
                    BackColor = UiCard,
                    BorderStyle = BorderStyle.FixedSingle
                };

                List<PrintHistoryEntry> filtered = new List<PrintHistoryEntry>();
                Action refreshList = () =>
                {
                    string q = txtSearch.Text.Trim().ToLowerInvariant();
                    filtered.Clear();
                    lst.Items.Clear();
                    foreach (var e in allHistory)
                    {
                        string hay = ((e.Summary ?? "") + " " + (e.ModeTag ?? "") + " " + (e.Material ?? "") + " " + Path.GetFileName(e.OutputPath ?? "") + " " + (e.Date ?? "")).ToLowerInvariant();
                        if (q.Length == 0 || hay.Contains(q))
                        {
                            filtered.Add(e);
                            lst.Items.Add(e.Summary ?? "");
                        }
                    }
                    if (lst.Items.Count > 0) lst.SelectedIndex = 0;
                };

                lst.DrawItem += (s, e) =>
                {
                    if (e.Index < 0 || e.Index >= filtered.Count) return;
                    var item = filtered[e.Index];
                    bool sel = (e.State & DrawItemState.Selected) == DrawItemState.Selected;
                    using (Brush bg = new SolidBrush(sel ? UiAccentSoft : UiCard)) e.Graphics.FillRectangle(bg, e.Bounds);

                    Color c1 = Color.Black, c2 = Color.White;
                    try { if (!string.IsNullOrEmpty(item.Color1Hex)) c1 = ColorTranslator.FromHtml(item.Color1Hex); } catch { }
                    try { if (!string.IsNullOrEmpty(item.Color2Hex)) c2 = ColorTranslator.FromHtml(item.Color2Hex); } catch { }
                    DrawColorSwatch(e.Graphics, e.Bounds.X + 10, e.Bounds.Y + 11, 24, item.ModeTag != "İsimli" && item.ModeTag != "Marka", c1, c2);

                    string topLine = string.Format("[{0}]  {1}", item.ModeTag, item.Summary);
                    string rightTop = string.Format("{0}  |  {1}", item.Material, item.Date);
                    bool exists = !string.IsNullOrEmpty(item.OutputPath) && File.Exists(item.OutputPath);
                    string botLine = string.IsNullOrEmpty(item.OutputPath) ? "(Dosya yolu yok)" : (Path.GetFileName(item.OutputPath) + (exists ? "  (Dosya Mevcut)" : "  (Dosya Taşınmış/Silinmiş)"));

                    using (Font fBold = UiF(9.25f, true))
                    using (Font fSmall = UiF(8f))
                    {
                        TextRenderer.DrawText(e.Graphics, topLine, fBold, new Rectangle(e.Bounds.X + 44, e.Bounds.Y + 4, e.Bounds.Width - 260, 20),
                            sel ? UiAccent : UiText, TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);
                        TextRenderer.DrawText(e.Graphics, rightTop, fSmall, new Rectangle(e.Bounds.Right - 216, e.Bounds.Y + 6, 206, 18),
                            UiMuted, TextFormatFlags.Right | TextFormatFlags.NoPrefix);
                        TextRenderer.DrawText(e.Graphics, botLine, fSmall, new Rectangle(e.Bounds.X + 44, e.Bounds.Y + 25, e.Bounds.Width - 60, 18),
                            exists ? Color.FromArgb(22, 163, 74) : UiMuted, TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);
                    }
                    using (Pen sep = new Pen(UiBorder)) e.Graphics.DrawLine(sep, e.Bounds.X, e.Bounds.Bottom - 1, e.Bounds.Right, e.Bounds.Bottom - 1);
                };

                txtSearch.TextChanged += (s, e) => refreshList();
                btnScan.Click += (s, e) =>
                {
                    using (FolderBrowserDialog fbd = new FolderBrowserDialog())
                    {
                        fbd.Description = "Eski .3mf klips dosyalarının bulunduğu klasörü seçin:";
                        fbd.SelectedPath = Path.GetDirectoryName(Application.ExecutablePath);
                        if (fbd.ShowDialog(dlg) == DialogResult.OK)
                        {
                            int n = ScanFolderIntoHistory(fbd.SelectedPath, allHistory);
                            refreshList();
                            MessageBox.Show(string.Format("{0} yeni .3mf kaydı geçmişe eklendi.", n), "Tarama Tamamlandı", MessageBoxButtons.OK, MessageBoxIcon.Information);
                        }
                    }
                };

                Button btnLoadForm = new Button { Text = "Forma Yükle", Location = new Point(16, 488), Size = new Size(140, 36), Font = UiF(9f, true) };
                Button btnAddBasket = new Button { Text = "Sepete Ekle", Location = new Point(164, 488), Size = new Size(130, 36), Font = UiF(9f, true) };
                Button btnOrca = new Button { Text = "Orca'da Aç", Location = new Point(302, 488), Size = new Size(120, 36), Font = UiF(9f) };
                Button btnFolder = new Button { Text = "Klasör", Location = new Point(430, 488), Size = new Size(90, 36), Font = UiF(9f) };
                Button btnDelete = new Button { Text = "Sil", Location = new Point(528, 488), Size = new Size(76, 36), Font = UiF(9f) };
                Button btnClose = new Button { Text = "Kapat", Location = new Point(754, 488), Size = new Size(90, 36), DialogResult = DialogResult.Cancel };

                Action doLoadToForm = () =>
                {
                    if (lst.SelectedIndex < 0 || lst.SelectedIndex >= filtered.Count) return;
                    var item = filtered[lst.SelectedIndex];
                    RingConfig cfg = !string.IsNullOrEmpty(item.ConfigJson) ? RingConfig.FromJson(item.ConfigJson) : null;
                    if (cfg == null && !string.IsNullOrEmpty(item.OutputPath) && File.Exists(item.OutputPath))
                        cfg = RingConfig.LoadFrom3mf(item.OutputPath);
                    if (cfg != null)
                    {
                        ApplyConfigToUI(cfg);
                        SaveLastSettings();
                        dlg.Close();
                    }
                    else
                    {
                        MessageBox.Show("Bu kayıt bir Sepet veya ayar verisi bulunamayan eski bir dosya; 'Sepete Ekle' veya 'Orca'da Aç' kullanabilirsiniz.", "Bilgi", MessageBoxButtons.OK, MessageBoxIcon.Information);
                    }
                };

                btnLoadForm.Click += (s, e) => doLoadToForm();
                lst.DoubleClick += (s, e) => doLoadToForm();

                btnAddBasket.Click += (s, e) =>
                {
                    if (lst.SelectedIndex < 0 || lst.SelectedIndex >= filtered.Count) return;
                    var item = filtered[lst.SelectedIndex];
                    if (!string.IsNullOrEmpty(item.BasketData))
                    {
                        var bItems = DeserializeBasketItems(item.BasketData);
                        if (bItems.Count > 0)
                        {
                            basketItems.AddRange(bItems);
                            RefreshBasketUi();
                            SetBasketDrawer(true);
                            dlg.Close();
                            return;
                        }
                    }
                    RingConfig cfg = !string.IsNullOrEmpty(item.ConfigJson) ? RingConfig.FromJson(item.ConfigJson) : null;
                    if (cfg == null && !string.IsNullOrEmpty(item.OutputPath) && File.Exists(item.OutputPath))
                        cfg = RingConfig.LoadFrom3mf(item.OutputPath);
                    if (cfg != null)
                    {
                        basketItems.Add(BasketItemFromConfig(cfg));
                        RefreshBasketUi();
                        SetBasketDrawer(true);
                        dlg.Close();
                    }
                };

                btnOrca.Click += (s, e) =>
                {
                    if (lst.SelectedIndex < 0 || lst.SelectedIndex >= filtered.Count) return;
                    var item = filtered[lst.SelectedIndex];
                    if (string.IsNullOrEmpty(item.OutputPath) || !File.Exists(item.OutputPath))
                    {
                        MessageBox.Show("Bu .3mf dosyası diskte bulunamadı; 'Forma Yükle' ile yeniden üretebilirsiniz.", "Dosya Bulunamadı", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                        return;
                    }
                    string orca = FindOrcaCliPath();
                    if (!string.IsNullOrEmpty(orca)) System.Diagnostics.Process.Start(orca, "\"" + item.OutputPath + "\"");
                    else System.Diagnostics.Process.Start(item.OutputPath);
                };

                btnFolder.Click += (s, e) =>
                {
                    if (lst.SelectedIndex < 0 || lst.SelectedIndex >= filtered.Count) return;
                    var item = filtered[lst.SelectedIndex];
                    if (!string.IsNullOrEmpty(item.OutputPath) && File.Exists(item.OutputPath))
                        System.Diagnostics.Process.Start("explorer.exe", "/select,\"" + item.OutputPath + "\"");
                };

                btnDelete.Click += (s, e) =>
                {
                    if (lst.SelectedIndex < 0 || lst.SelectedIndex >= filtered.Count) return;
                    var item = filtered[lst.SelectedIndex];
                    allHistory.Remove(item);
                    SavePrintHistory(allHistory);
                    refreshList();
                };

                refreshList();
                dlg.Controls.AddRange(new Control[] { lblSearch, txtSearch, btnScan, lst, btnLoadForm, btnAddBasket, btnOrca, btnFolder, btnDelete, btnClose });
                dlg.CancelButton = btnClose;
                dlg.ShowDialog(this);
            }
        }

        private class ContactEntry
        {
            public string UpdatedAt = "";
            public string TopText = "";
            public string BotText = "";
            public string ModeTag = "İsimli";
            public string Material = "PLA";
            public string LayerHeight = "0.12";
            public string Color1Hex = "#18181B";
            public string Color2Hex = "#FFFFFF";
            public string ConfigJson = "";
        }

        private static string GetContactsFilePath()
        {
            string dir = GetUserSettingsDir();
            if (!Directory.Exists(dir)) Directory.CreateDirectory(dir);
            return Path.Combine(dir, "rehber.txt");
        }

        private static List<ContactEntry> LoadContacts()
        {
            List<ContactEntry> list = new List<ContactEntry>();
            try
            {
                string path = GetContactsFilePath();
                if (!File.Exists(path)) return list;
                foreach (string line in File.ReadAllLines(path, Encoding.UTF8))
                {
                    if (string.IsNullOrEmpty(line)) continue;
                    string[] p = line.Split('\t');
                    if (p.Length < 9) continue;
                    list.Add(new ContactEntry
                    {
                        UpdatedAt = p[0],
                        TopText = FromB64(p[1]),
                        BotText = FromB64(p[2]),
                        ModeTag = p[3],
                        Material = p[4],
                        LayerHeight = p[5],
                        Color1Hex = p[6],
                        Color2Hex = p[7],
                        ConfigJson = FromB64(p[8])
                    });
                }
            }
            catch { }
            return list;
        }

        private static void SaveContacts(List<ContactEntry> list)
        {
            try
            {
                List<string> lines = new List<string>();
                foreach (var c in list)
                {
                    lines.Add(string.Join("\t", new string[] {
                        c.UpdatedAt ?? "",
                        ToB64(c.TopText ?? ""),
                        ToB64(c.BotText ?? ""),
                        c.ModeTag ?? "İsimli",
                        c.Material ?? "PLA",
                        c.LayerHeight ?? "0.12",
                        c.Color1Hex ?? "#18181B",
                        c.Color2Hex ?? "#FFFFFF",
                        ToB64(c.ConfigJson ?? "")
                    }));
                }
                File.WriteAllLines(GetContactsFilePath(), lines.ToArray(), Encoding.UTF8);
            }
            catch { }
        }

        private ContactEntry CaptureCurrentContactEntry()
        {
            RingConfig curCfg = GetCurrentConfig();
            string topT = curCfg.TopText ?? "";
            string botT = curCfg.BotText ?? "";
            string mTag = (curCfg.Mode == GeneratorMode.MarkaTipi) ? "Marka" : ((curCfg.Mode == GeneratorMode.SiraliKlips) ? "Sıralı" : "İsimli");
            return new ContactEntry
            {
                UpdatedAt = DateTime.Now.ToString("yyyy-MM-dd HH:mm"),
                TopText = topT,
                BotText = botT,
                ModeTag = mTag,
                Material = curCfg.Material ?? "PLA",
                LayerHeight = curCfg.SeqLayerHeight.ToString("0.00", CultureInfo.InvariantCulture),
                Color1Hex = !string.IsNullOrEmpty(curCfg.FlatBgColorHex) ? curCfg.FlatBgColorHex : curCfg.Color1Hex,
                Color2Hex = !string.IsNullOrEmpty(curCfg.FlatTextColorHex) ? curCfg.FlatTextColorHex : curCfg.Color2Hex,
                ConfigJson = curCfg.ToJson()
            };
        }

        private bool UpsertCurrentContact(List<ContactEntry> allContacts, out ContactEntry saved, bool showWarnIfEmpty)
        {
            saved = CaptureCurrentContactEntry();
            if (string.IsNullOrEmpty(saved.TopText))
            {
                if (showWarnIfEmpty)
                    MessageBox.Show(this, "Lütfen önce Ad Soyad / Üst Yazı alanını doldurun.", "Uyarı", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return false;
            }
            int existingIdx = -1;
            for (int i = 0; i < allContacts.Count; i++)
            {
                if (string.Equals(allContacts[i].TopText, saved.TopText, StringComparison.OrdinalIgnoreCase) &&
                    string.Equals(allContacts[i].BotText, saved.BotText, StringComparison.OrdinalIgnoreCase))
                {
                    existingIdx = i;
                    break;
                }
            }
            if (existingIdx >= 0) allContacts.RemoveAt(existingIdx);
            allContacts.Insert(0, saved);
            SaveContacts(allContacts);
            return true;
        }

        private void QuickAddCurrentToContacts()
        {
            List<ContactEntry> allContacts = LoadContacts();
            ContactEntry saved;
            if (!UpsertCurrentContact(allContacts, out saved, true)) return;
            AppendLog(string.Format("Rehbere eklendi: {0} | {1} ({2}, {3} mm)", saved.TopText, saved.BotText, saved.Material, saved.LayerHeight));
            MessageBox.Show(this, string.Format("'{0}' ({1}) mevcut son ayarlarıyla rehbere kaydedildi.", saved.TopText, saved.BotText),
                "Rehbere Eklendi", MessageBoxButtons.OK, MessageBoxIcon.Information);
        }

        private void ShowContactsDialog()
        {
            List<ContactEntry> allContacts = LoadContacts();

            using (Form dlg = new Form())
            {
                dlg.Text = "Kişi Rehberi (Sürekli Baskı Müşterileri)";
                dlg.ClientSize = new Size(860, 540);
                dlg.FormBorderStyle = FormBorderStyle.FixedDialog;
                dlg.StartPosition = FormStartPosition.CenterParent;
                dlg.MaximizeBox = false; dlg.MinimizeBox = false;
                dlg.BackColor = UiBg;

                Label lblSearch = new Label { Text = "Ara:", Location = new Point(16, 18), Size = new Size(34, 20), Font = UiF(9f, true), ForeColor = UiText };
                TextBox txtSearch = new TextBox { Location = new Point(54, 15), Size = new Size(516, 26), Font = UiF(9.5f) };
                Button btnAddCurrent = new Button { Text = "+ Mevcut Ayarlarla Rehbere Ekle", Location = new Point(580, 13), Size = new Size(264, 30), Font = UiF(8.75f, true) };

                ListBox lst = new ListBox
                {
                    Location = new Point(16, 52),
                    Size = new Size(828, 424),
                    DrawMode = DrawMode.OwnerDrawFixed,
                    ItemHeight = 46,
                    IntegralHeight = false,
                    BackColor = UiCard,
                    BorderStyle = BorderStyle.FixedSingle
                };

                List<ContactEntry> filtered = new List<ContactEntry>();
                Action refreshList = () =>
                {
                    string q = txtSearch.Text.Trim().ToLowerInvariant();
                    filtered.Clear();
                    lst.Items.Clear();
                    foreach (var c in allContacts)
                    {
                        string hay = ((c.TopText ?? "") + " " + (c.BotText ?? "") + " " + (c.ModeTag ?? "") + " " + (c.Material ?? "")).ToLowerInvariant();
                        if (q.Length == 0 || hay.Contains(q))
                        {
                            filtered.Add(c);
                            lst.Items.Add(c.TopText ?? "");
                        }
                    }
                    if (lst.Items.Count > 0) lst.SelectedIndex = 0;
                };

                lst.DrawItem += (s, e) =>
                {
                    if (e.Index < 0 || e.Index >= filtered.Count) return;
                    var item = filtered[e.Index];
                    bool sel = (e.State & DrawItemState.Selected) == DrawItemState.Selected;
                    using (Brush bg = new SolidBrush(sel ? UiAccentSoft : UiCard)) e.Graphics.FillRectangle(bg, e.Bounds);

                    Color c1 = Color.Black, c2 = Color.White;
                    try { if (!string.IsNullOrEmpty(item.Color1Hex)) c1 = ColorTranslator.FromHtml(item.Color1Hex); } catch { }
                    try { if (!string.IsNullOrEmpty(item.Color2Hex)) c2 = ColorTranslator.FromHtml(item.Color2Hex); } catch { }
                    DrawColorSwatch(e.Graphics, e.Bounds.X + 10, e.Bounds.Y + 11, 24, false, c1, c2);

                    string topLine = string.IsNullOrEmpty(item.BotText) ? item.TopText : (item.TopText + "   |   " + item.BotText);
                    string subLine = string.Format("[{0}]  ·  {1}  ·  {2} mm  ·  Son kayıt: {3}",
                        item.ModeTag, item.Material, item.LayerHeight, item.UpdatedAt);
                    TextRenderer.DrawText(e.Graphics, topLine, UiF(9.5f, true), new Rectangle(e.Bounds.X + 44, e.Bounds.Y + 5, e.Bounds.Width - 54, 20), UiText, TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix);
                    TextRenderer.DrawText(e.Graphics, subLine, UiF(8f), new Rectangle(e.Bounds.X + 44, e.Bounds.Y + 24, e.Bounds.Width - 54, 18), UiMuted, TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix);
                };

                txtSearch.TextChanged += (s, e) => refreshList();

                btnAddCurrent.Click += (s, e) =>
                {
                    ContactEntry saved;
                    if (!UpsertCurrentContact(allContacts, out saved, true)) return;
                    refreshList();
                };

                Button btnLoadForm = new Button { Text = "Forma Yükle", Location = new Point(16, 488), Size = new Size(134, 36), Font = UiF(9f, true) };
                Button btnAddBasket = new Button { Text = "+ Sepete Ekle", Location = new Point(158, 488), Size = new Size(124, 36), Font = UiF(9f, true) };
                Button btnUpdateSel = new Button { Text = "Son Ayarlarla Güncelle", Location = new Point(290, 488), Size = new Size(162, 36) };
                Button btnCopyLine = new Button { Text = "Çoklu Liste İçin Kopyala", Location = new Point(460, 488), Size = new Size(168, 36) };
                Button btnDelete = new Button { Text = "Sil", Location = new Point(636, 488), Size = new Size(92, 36) };
                Button btnClose = new Button { Text = "Kapat", Location = new Point(736, 488), Size = new Size(108, 36), DialogResult = DialogResult.Cancel };

                Action loadSelected = () =>
                {
                    if (lst.SelectedIndex < 0 || lst.SelectedIndex >= filtered.Count) return;
                    var item = filtered[lst.SelectedIndex];
                    RingConfig cfg = !string.IsNullOrEmpty(item.ConfigJson) ? RingConfig.FromJson(item.ConfigJson) : null;
                    if (cfg != null) ApplyConfigToUI(cfg, true);
                    else
                    {
                        if (txtTopText != null) txtTopText.Text = item.TopText;
                        if (txtBotText != null) txtBotText.Text = item.BotText;
                    }
                    dlg.Close();
                };

                btnLoadForm.Click += (s, e) => loadSelected();
                lst.DoubleClick += (s, e) => loadSelected();

                btnAddBasket.Click += (s, e) =>
                {
                    if (lst.SelectedIndex < 0 || lst.SelectedIndex >= filtered.Count) return;
                    var item = filtered[lst.SelectedIndex];
                    RingConfig cfg = !string.IsNullOrEmpty(item.ConfigJson) ? RingConfig.FromJson(item.ConfigJson) : GetCurrentConfig();
                    if (cfg == null) cfg = GetCurrentConfig();
                    var flatIt = BasketItemFromConfig(cfg);
                    flatIt.IsTwoColorBody = false;
                    flatIt.Color1Hex = ColorToHex(flatBgColor);
                    flatIt.Color2Hex = ColorToHex(flatTextColor);
                    flatIt.ColorLabel = GuessColorName(flatBgColor) + " / " + GuessColorName(flatTextColor);
                    basketItems.Add(flatIt);
                    if (cfg.ModelHeightMm >= 7.5)
                    {
                        var dualIt = BasketItemFromConfig(cfg);
                        dualIt.IsTwoColorBody = true;
                        dualIt.Color1Hex = ColorToHex(dualBotColor);
                        dualIt.Color2Hex = ColorToHex(dualTopColor);
                        dualIt.Color3Hex = isDualTextCross ? "CROSS" : ColorToHex(dualTextColor);
                        dualIt.ColorLabel = GuessColorName(dualBotColor) + "-" + GuessColorName(dualTopColor) + " / " + (isDualTextCross ? "Çapraz" : GuessColorName(dualTextColor));
                        basketItems.Add(dualIt);
                    }
                    RefreshBasketUi(basketItems.Count - 1);
                    SetBasketDrawer(true);
                    dlg.Close();
                };

                btnUpdateSel.Click += (s, e) =>
                {
                    if (lst.SelectedIndex < 0 || lst.SelectedIndex >= filtered.Count) return;
                    var old = filtered[lst.SelectedIndex];
                    var nc = CaptureCurrentContactEntry();
                    if (string.IsNullOrEmpty(nc.TopText)) return;
                    int idx = allContacts.IndexOf(old);
                    if (idx >= 0) allContacts[idx] = nc;
                    SaveContacts(allContacts);
                    refreshList();
                };

                btnCopyLine.Click += (s, e) =>
                {
                    if (filtered.Count == 0) return;
                    List<string> rows = new List<string>();
                    foreach (var c in filtered)
                    {
                        if (string.IsNullOrEmpty(c.BotText)) rows.Add(c.TopText);
                        else rows.Add(c.TopText + " | " + c.BotText);
                    }
                    Clipboard.SetText(string.Join("\r\n", rows.ToArray()));
                    MessageBox.Show(dlg, string.Format("{0} kişi panoya kopyalandı.\n4-Renk Kombinasyon penceresindeki sağ listeye yapıştırabilirsiniz.", rows.Count),
                        "Kopyalandı", MessageBoxButtons.OK, MessageBoxIcon.Information);
                };

                btnDelete.Click += (s, e) =>
                {
                    if (lst.SelectedIndex < 0 || lst.SelectedIndex >= filtered.Count) return;
                    var item = filtered[lst.SelectedIndex];
                    allContacts.Remove(item);
                    SaveContacts(allContacts);
                    refreshList();
                };

                refreshList();
                dlg.Controls.AddRange(new Control[] { lblSearch, txtSearch, btnAddCurrent, lst, btnLoadForm, btnAddBasket, btnUpdateSel, btnCopyLine, btnDelete, btnClose });
                dlg.CancelButton = btnClose;
                dlg.ShowDialog(this);
            }
        }

        private void BtnLoad3mf_Click(object sender, EventArgs e)
        {
            using (OpenFileDialog ofd = new OpenFileDialog())
            {
                ofd.Title = "Ayarlarını veya Klipslerini Yüklemek İstediğiniz .3mf Dosyasını Seçin (Çoklu Seçim Destekli)";
                ofd.Filter = "Güvercin Halkası Dosyaları (*.3mf;*_bilgi.txt;*.json)|*.3mf;*_bilgi.txt;*.json|Tüm Dosyalar (*.*)|*.*";
                ofd.InitialDirectory = AppDomain.CurrentDomain.BaseDirectory;
                ofd.Multiselect = true;
                if (ofd.ShowDialog() == DialogResult.OK && ofd.FileNames != null && ofd.FileNames.Length > 0)
                {
                    if (ofd.FileNames.Length == 1)
                    {
                        ApplySettingsFromFile(ofd.FileNames[0]);
                    }
                    else
                    {
                        int fileCount;
                        int added = ImportFilesIntoBasket(ofd.FileNames, out fileCount);
                        MessageBox.Show(string.Format("{0} dosyadan toplam {1} kalem klips sepete eklendi!", fileCount, added),
                            "Sepete Eklendi", MessageBoxButtons.OK, MessageBoxIcon.Information);
                    }
                }
            }
        }

        private void BtnBasketAdd3mf_Click(object sender, EventArgs e)
        {
            using (OpenFileDialog ofd = new OpenFileDialog())
            {
                ofd.Title = "Sepete Eklemek İstediğiniz .3mf Dosyalarını Seçin (Çoklu Seçim Destekli)";
                ofd.Filter = "3MF Dosyaları (*.3mf)|*.3mf|Tüm Dosyalar (*.*)|*.*";
                ofd.InitialDirectory = AppDomain.CurrentDomain.BaseDirectory;
                ofd.Multiselect = true;
                if (ofd.ShowDialog() == DialogResult.OK && ofd.FileNames != null && ofd.FileNames.Length > 0)
                {
                    int fileCount;
                    int added = ImportFilesIntoBasket(ofd.FileNames, out fileCount);
                    if (added > 0)
                    {
                        MessageBox.Show(string.Format("{0} dosyadan toplam {1} kalem klips sepete eklendi!", fileCount, added),
                            "Sepete Eklendi", MessageBoxButtons.OK, MessageBoxIcon.Information);
                    }
                }
            }
        }

        private int ImportFilesIntoBasket(string[] paths, out int loadedFiles)
        {
            loadedFiles = 0;
            int totalAdded = 0;
            bool anyFontExtracted = false;
            foreach (string path in paths)
            {
                if (string.IsNullOrEmpty(path) || !File.Exists(path)) continue;
                string bData = Read3mfBasketAndFonts(path, ref anyFontExtracted);
                List<BasketItem> fileItems = !string.IsNullOrEmpty(bData) ? DeserializeBasketItems(bData) : null;
                if (fileItems == null || fileItems.Count == 0)
                {
                    RingConfig cfg = RingConfig.LoadFrom3mf(path);
                    fileItems = ExtractBasketItemsFromModelSettings(path, cfg);
                    if ((fileItems == null || fileItems.Count == 0) && cfg != null)
                        fileItems = new List<BasketItem> { BasketItemFromConfig(cfg) };
                }
                if (fileItems != null && fileItems.Count > 0)
                {
                    basketItems.AddRange(fileItems);
                    totalAdded += fileItems.Count;
                    loadedFiles++;
                }
            }
            if (anyFontExtracted)
            {
                RefreshFontLists();
                AppendLog("3MF içindeki gömülü özel fontlar yerel 'Fonts' klasörüne aktarıldı.");
            }
            if (totalAdded > 0)
            {
                RefreshBasketUi(basketItems.Count - 1);
                SetBasketDrawer(true);
                AppendLog(string.Format("{0} dosyadan {1} kalem klips sepete eklendi.", loadedFiles, totalAdded));
            }
            return totalAdded;
        }

        private string Read3mfBasketAndFonts(string path, ref bool anyFontExtracted)
        {
            string loadedBasketData = null;
            if (!path.EndsWith(".3mf", StringComparison.OrdinalIgnoreCase) || !File.Exists(path)) return null;
            try
            {
                using (ZipArchive zip = ZipFile.OpenRead(path))
                {
                    var bEntry = zip.GetEntry("Metadata/pigeon_basket.txt");
                    if (bEntry != null)
                    {
                        using (StreamReader sr = new StreamReader(bEntry.Open(), Encoding.UTF8))
                            loadedBasketData = sr.ReadToEnd();
                    }
                    foreach (var entry in zip.Entries)
                    {
                        if (entry.FullName.StartsWith("Metadata/Fonts/", StringComparison.OrdinalIgnoreCase) &&
                            (entry.Name.EndsWith(".ttf", StringComparison.OrdinalIgnoreCase) || entry.Name.EndsWith(".otf", StringComparison.OrdinalIgnoreCase)))
                        {
                            string dest = Path.Combine(FontManager.FontsDirectory, entry.Name);
                            if (!File.Exists(dest))
                            {
                                entry.ExtractToFile(dest, true);
                                anyFontExtracted = true;
                            }
                            FontManager.LoadFontFile(dest);
                        }
                    }
                }
            }
            catch { }
            return loadedBasketData;
        }

        private List<BasketItem> ExtractBasketItemsFromModelSettings(string path, RingConfig baseCfg)
        {
            var result = new List<BasketItem>();
            if (string.IsNullOrEmpty(path) || !path.EndsWith(".3mf", StringComparison.OrdinalIgnoreCase) || !File.Exists(path))
                return result;
            try
            {
                using (ZipArchive zip = ZipFile.OpenRead(path))
                {
                    var msEntry = zip.GetEntry("Metadata/model_settings.config");
                    if (msEntry == null) return result;
                    string msXml;
                    using (var sr = new StreamReader(msEntry.Open(), Encoding.UTF8)) msXml = sr.ReadToEnd();

                    List<string> palette = new List<string>();
                    var projEntry = zip.GetEntry("Metadata/project_settings.config");
                    if (projEntry != null)
                    {
                        string pJson;
                        using (var sr = new StreamReader(projEntry.Open(), Encoding.UTF8)) pJson = sr.ReadToEnd();
                        var mc = System.Text.RegularExpressions.Regex.Match(pJson, "\"filament_colour\"\\s*:\\s*\\[(.*?)\\]", System.Text.RegularExpressions.RegexOptions.Singleline);
                        if (mc.Success)
                        {
                            foreach (System.Text.RegularExpressions.Match mh in System.Text.RegularExpressions.Regex.Matches(mc.Groups[1].Value, "\"(#[0-9A-Fa-f]{6})\""))
                                palette.Add(mh.Groups[1].Value.ToUpperInvariant());
                        }
                    }
                    Func<int, string> extColor = extIdx =>
                    {
                        int i = extIdx - 1;
                        return (i >= 0 && i < palette.Count) ? palette[i] : "#18181B";
                    };

                    Dictionary<string, int> qtyByObjId = new Dictionary<string, int>(StringComparer.Ordinal);
                    Dictionary<string, double> hByObjId = new Dictionary<string, double>(StringComparer.Ordinal);
                    var mEntry = zip.GetEntry("3D/3dmodel.model");
                    if (mEntry != null)
                    {
                        string mXml;
                        using (var sr = new StreamReader(mEntry.Open(), Encoding.UTF8)) mXml = sr.ReadToEnd();
                        var mDoc = System.Xml.Linq.XDocument.Parse(mXml);
                        foreach (var itEl in mDoc.Descendants())
                        {
                            if (itEl.Name.LocalName != "item") continue;
                            var oidAttr = itEl.Attribute("objectid");
                            if (oidAttr == null) continue;
                            string oid = oidAttr.Value;
                            qtyByObjId[oid] = (qtyByObjId.ContainsKey(oid) ? qtyByObjId[oid] : 0) + 1;
                            if (!hByObjId.ContainsKey(oid))
                            {
                                var trAttr = itEl.Attribute("transform");
                                if (trAttr != null)
                                {
                                    var parts = trAttr.Value.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
                                    double zs;
                                    if (parts.Length >= 9 && double.TryParse(parts[8], NumberStyles.Any, CultureInfo.InvariantCulture, out zs))
                                        hByObjId[oid] = NormalizeModelHeightMm(zs * 9.0);
                                }
                            }
                        }
                    }

                    var xdoc = System.Xml.Linq.XDocument.Parse(msXml);
                    var seqGroups = new Dictionary<string, BasketItem>(StringComparer.Ordinal);

                    foreach (var obj in xdoc.Descendants("object"))
                    {
                        var idAttr = obj.Attribute("id");
                        if (idAttr == null) continue;
                        string oid = idAttr.Value;
                        int qty = qtyByObjId.ContainsKey(oid) ? qtyByObjId[oid] : 1;
                        double objH = hByObjId.ContainsKey(oid) ? hByObjId[oid] : (baseCfg != null ? NormalizeModelHeightMm(baseCfg.ModelHeightMm) : 9.00);

                        string objName = "";
                        foreach (var md in obj.Elements("metadata"))
                        {
                            if ((string)md.Attribute("key") == "name") { objName = (string)md.Attribute("value") ?? ""; break; }
                        }

                        bool hasCift = false, hasTextTop = false;
                        int ringExt = 1, topExt = 2, botExt = 2;
                        string seqLabel = null;
                        foreach (var part in obj.Elements("part"))
                        {
                            string pName = "";
                            int pExt = 1;
                            foreach (var md in part.Elements("metadata"))
                            {
                                string k = (string)md.Attribute("key");
                                string v = (string)md.Attribute("value") ?? "";
                                if (k == "name") pName = v;
                                else if (k == "extruder") int.TryParse(v, out pExt);
                            }
                            if (pName == "ring_cift_renk") { hasCift = true; ringExt = pExt; }
                            else if (pName == "ring_whole") { ringExt = pExt; }
                            else if (pName == "text_top") { hasTextTop = true; topExt = pExt; }
                            else if (pName == "text_bot") { botExt = pExt; }
                            else if (pName.StartsWith("text_", StringComparison.OrdinalIgnoreCase))
                            {
                                seqLabel = pName.Substring(5);
                                topExt = pExt;
                                botExt = pExt;
                            }
                        }
                        if (!hasTextTop && seqLabel == null && !objName.StartsWith("Klips_", StringComparison.OrdinalIgnoreCase))
                            continue;

                        RingConfig cfgCopy = baseCfg ?? new RingConfig();
                        string c1 = extColor(ringExt);
                        string c2 = hasCift ? extColor(botExt == ringExt ? topExt : botExt) : extColor(topExt);
                        string c3 = extColor(topExt);
                        if (hasCift && topExt != botExt && (topExt == ringExt || botExt == ringExt))
                            c3 = "CROSS";

                        if (seqLabel != null)
                        {
                            string gKey = string.Format(CultureInfo.InvariantCulture, "{0}|{1}|{2}|{3}|{4:F2}", hasCift ? 1 : 0, c1, c2, c3, objH);
                            BasketItem grp;
                            if (!seqGroups.TryGetValue(gKey, out grp))
                            {
                                grp = BasketItemFromConfig(cfgCopy);
                                grp.Mode = GeneratorMode.SiraliKlips;
                                grp.ModelHeightMm = objH;
                                grp.IsTwoColorBody = hasCift && objH > 5.0;
                                grp.Color1Hex = c1;
                                grp.Color2Hex = c2;
                                grp.Color3Hex = c3;
                                grp.ColorLabel = c1 + " / " + (c3 == "CROSS" ? "Çapraz" : c2);
                                grp.Quantity = qty;
                                grp.SeqCustomLabels = new List<string>();
                                seqGroups[gKey] = grp;
                                result.Add(grp);
                            }
                            if (!grp.SeqCustomLabels.Contains(seqLabel))
                                grp.SeqCustomLabels.Add(seqLabel);
                        }
                        else
                        {
                            BasketItem it = BasketItemFromConfig(cfgCopy);
                            it.Mode = (cfgCopy.Mode == GeneratorMode.MarkaTipi) ? GeneratorMode.MarkaTipi : GeneratorMode.IsimliKlips;
                            it.ModelHeightMm = objH;
                            it.IsTwoColorBody = hasCift && objH > 5.0;
                            string cleanName = objName;
                            if (cleanName.StartsWith("Klips_", StringComparison.OrdinalIgnoreCase)) cleanName = cleanName.Substring(6);
                            if (cleanName.EndsWith("_Cift", StringComparison.OrdinalIgnoreCase)) cleanName = cleanName.Substring(0, cleanName.Length - 5);
                            else if (cleanName.EndsWith("_Duz", StringComparison.OrdinalIgnoreCase)) cleanName = cleanName.Substring(0, cleanName.Length - 4);
                            if (!string.IsNullOrWhiteSpace(cleanName)) it.TopText = cleanName.Trim();
                            it.Color1Hex = c1;
                            it.Color2Hex = c2;
                            it.Color3Hex = c3;
                            it.ColorLabel = c1 + " / " + (c3 == "CROSS" ? "Çapraz" : c2);
                            it.Quantity = qty;
                            result.Add(it);
                        }
                    }
                }
            }
            catch { }
            return result;
        }

        private void BtnViewInfo_Click(object sender, EventArgs e)
        {
            string targetTxt = "";
            if (!string.IsNullOrEmpty(lastGeneratedPath))
            {
                string baseDir = Path.GetDirectoryName(lastGeneratedPath);
                string baseName = Path.GetFileNameWithoutExtension(lastGeneratedPath);
                string cand = Path.Combine(baseDir, baseName + "_bilgi.txt");
                if (File.Exists(cand)) targetTxt = cand;
            }

            if (string.IsNullOrEmpty(targetTxt))
            {
                string topText = txtTopText.Text.Trim();
                string safe = MakeSafeFileName(topText);
                string cand = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, safe + "_bilgi.txt");
                if (File.Exists(cand)) targetTxt = cand;
            }

            if (!string.IsNullOrEmpty(targetTxt) && File.Exists(targetTxt))
            {
                try
                {
                    System.Diagnostics.Process.Start("notepad.exe", "\"" + targetTxt + "\"");
                }
                catch (Exception ex)
                {
                    MessageBox.Show("Rapor dosyası açılamadı: " + ex.Message, "Hata", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                }
            }
            else
            {
                MessageBox.Show("Açılacak bir ayar bilgi raporu (_bilgi.txt) bulunamadı. Önce bir halka dosyası oluşturunuz veya yükleyiniz.", "Bilgi", MessageBoxButtons.OK, MessageBoxIcon.Information);
            }
        }

        private void BtnAddCustomFont_Click(object sender, EventArgs e)
        {
            using (OpenFileDialog ofd = new OpenFileDialog())
            {
                ofd.Title = "Uygulamaya Gömülecek Font Dosyasını Seçin (.ttf veya .otf)";
                ofd.Filter = "Yazı Tipi Dosyaları (*.ttf;*.otf)|*.ttf;*.otf|TrueType Font (*.ttf)|*.ttf|OpenType Font (*.otf)|*.otf|Tüm Dosyalar (*.*)|*.*";
                ofd.Multiselect = true;

                if (ofd.ShowDialog() == DialogResult.OK)
                {
                    List<string> addedNames = new List<string>();
                    foreach (string sourceFile in ofd.FileNames)
                    {
                        try
                        {
                            string fileName = Path.GetFileName(sourceFile);
                            string destFile = Path.Combine(FontManager.FontsDirectory, fileName);
                            if (!string.Equals(Path.GetFullPath(sourceFile), Path.GetFullPath(destFile), StringComparison.OrdinalIgnoreCase))
                            {
                                File.Copy(sourceFile, destFile, true);
                            }

                            List<FontFamily> loaded = FontManager.LoadFontFile(destFile);
                            foreach (var lf in loaded)
                            {
                                if (!addedNames.Contains(lf.Name))
                                {
                                    addedNames.Add(lf.Name);
                                    AppendLog(string.Format("Özel font başarıyla yüklendi: '{0}' ({1})", lf.Name, fileName));
                                }
                            }
                        }
                        catch (Exception ex)
                        {
                            MessageBox.Show("Font yüklenirken hata: " + ex.Message, "Hata", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                        }
                    }

                    if (addedNames.Count > 0)
                    {
                        string lastAdded = addedNames[addedNames.Count - 1];
                        RefreshFontLists(lastAdded, null);

                        MessageBox.Show(string.Format("Seçilen fontlar başarıyla uygulamaya gömüldü ve 'Fonts' klasörüne kaydedildi:\n\n{0}\n\nBu klasörü hangi bilgisayara taşırsanız taşıyın, fontlarınız otomatik olarak çalışacaktır.",
                            string.Join("\n", addedNames.ToArray())),
                            "Fontlar Başarıyla Yüklendi", MessageBoxButtons.OK, MessageBoxIcon.Information);
                    }
                    else
                    {
                        RefreshFontLists();
                    }
                }
            }
        }

        private void BtnOpenFontsFolder_Click(object sender, EventArgs e)
        {
            try
            {
                string dir = FontManager.FontsDirectory;
                System.Diagnostics.Process.Start("explorer.exe", dir);
            }
            catch (Exception ex)
            {
                MessageBox.Show("Font klasörü açılamadı: " + ex.Message, "Hata", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }

        private void ApplySettingsFromFile(string path)
        {
            bool anyExtracted = false;
            string loadedBasketData = Read3mfBasketAndFonts(path, ref anyExtracted);
            if (anyExtracted)
            {
                RefreshFontLists();
                AppendLog("3MF içindeki gömülü özel fontlar yerel 'Fonts' klasörüne aktarıldı.");
            }

            RingConfig cfg = RingConfig.LoadFrom3mf(path);
            if (cfg == null)
            {
                MessageBox.Show("Seçilen dosyadan ayar verisi okunamadı:\n" + path, "Uyarı", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }

            ApplyConfigToUI(cfg);
            if (path.EndsWith(".3mf", StringComparison.OrdinalIgnoreCase))
            {
                lastGeneratedPath = path;
            }
            int loadedBasketCount = 0;
            bool appendedToBasket = false;
            List<BasketItem> bItems = !string.IsNullOrEmpty(loadedBasketData) ? DeserializeBasketItems(loadedBasketData) : null;
            if ((bItems == null || bItems.Count == 0) && path.EndsWith(".3mf", StringComparison.OrdinalIgnoreCase))
            {
                bItems = ExtractBasketItemsFromModelSettings(path, cfg);
                if ((bItems == null || bItems.Count == 0) && basketItems.Count > 0)
                    bItems = new List<BasketItem> { BasketItemFromConfig(cfg) };
            }
            if (bItems != null && bItems.Count > 0)
            {
                bool shouldAdd = true;
                if (basketItems.Count > 0)
                {
                    DialogResult dr = MessageBox.Show(
                        string.Format("Sepette zaten {0} kalem var.\n\n• Evet: '{1}' içindeki {2} kalemi mevcut sepete EKLE\n• Hayır: Mevcut sepeti temizleyip bununla DEĞİŞTİR\n• İptal: Sepete dokunma (yalnızca form ayarlarını yükle)",
                            basketItems.Count, Path.GetFileName(path), bItems.Count),
                        "Sepete Yükleme Seçeneği", MessageBoxButtons.YesNoCancel, MessageBoxIcon.Question);
                    if (dr == DialogResult.Cancel) shouldAdd = false;
                    else if (dr == DialogResult.No) basketItems.Clear();
                    else appendedToBasket = true;
                }
                if (shouldAdd)
                {
                    basketItems.AddRange(bItems);
                    RefreshBasketUi(basketItems.Count - 1);
                    SetBasketDrawer(true);
                    loadedBasketCount = bItems.Count;
                }
            }
            AppendLog(string.Format("Ayarlar '{0}' dosyasından başarıyla yüklendi.", Path.GetFileName(path)));
            string loadMsg = loadedBasketCount > 0
                ? string.Format("'{0}' dosyasından {1} kalemlik baskı sepeti {2}!\n\nMalzeme: {3} · Katman: {4:0.00} mm",
                    Path.GetFileName(path), loadedBasketCount, appendedToBasket ? "mevcut sepete eklendi" : "yüklendi", cfg.Material, cfg.SeqLayerHeight)
                : string.Format("'{0}' dosyasının ayarları başarıyla yüklendi!\n\nMod: {1}\nÜst/İsim: {2}\nAlt/Tel: {3}\nMalzeme: {4}",
                    Path.GetFileName(path), cfg.Mode, cfg.TopText, cfg.BotText, cfg.Material);
            MessageBox.Show(loadMsg, "Ayarlar Yüklendi", MessageBoxButtons.OK, MessageBoxIcon.Information);
        }

        private void ApplyConfigToUI(RingConfig cfg, bool preserveColors = false)
        {
            if (cfg == null) return;
            SetMode(cfg.Mode);

            if (cfg.TopText != null) txtTopText.Text = cfg.TopText;
            if (cfg.BotText != null) txtBotText.Text = cfg.BotText;

            // Üst Yazı Ayarları
            if (cfg.TextHeightTopMm >= (double)numTextHeightTop.Minimum && cfg.TextHeightTopMm <= (double)numTextHeightTop.Maximum)
                numTextHeightTop.Value = (decimal)cfg.TextHeightTopMm;
            if (numStretchTop != null && cfg.StretchTop >= (double)numStretchTop.Minimum && cfg.StretchTop <= (double)numStretchTop.Maximum)
                numStretchTop.Value = (decimal)cfg.StretchTop;
            if (cfg.CharGapTopMm >= (double)numCharGapTop.Minimum && cfg.CharGapTopMm <= (double)numCharGapTop.Maximum)
                numCharGapTop.Value = (decimal)cfg.CharGapTopMm;
            if (cfg.WidthScaleTop >= (double)numWidthScaleTop.Minimum && cfg.WidthScaleTop <= (double)numWidthScaleTop.Maximum)
                numWidthScaleTop.Value = (decimal)cfg.WidthScaleTop;

            // Alt Yazı Ayarları
            if (cfg.TextHeightBotMm >= (double)numTextHeightBot.Minimum && cfg.TextHeightBotMm <= (double)numTextHeightBot.Maximum)
                numTextHeightBot.Value = (decimal)cfg.TextHeightBotMm;
            if (numStretchBot != null && cfg.StretchBot >= (double)numStretchBot.Minimum && cfg.StretchBot <= (double)numStretchBot.Maximum)
                numStretchBot.Value = (decimal)cfg.StretchBot;
            if (cfg.CharGapBotMm >= (double)numCharGapBot.Minimum && cfg.CharGapBotMm <= (double)numCharGapBot.Maximum)
                numCharGapBot.Value = (decimal)cfg.CharGapBotMm;
            if (cfg.WidthScaleBot >= (double)numWidthScaleBot.Minimum && cfg.WidthScaleBot <= (double)numWidthScaleBot.Maximum)
                numWidthScaleBot.Value = (decimal)cfg.WidthScaleBot;

            // Sıralı Ayarlar
            if (cfg.StartNum >= (int)numSeqStart.Minimum && cfg.StartNum <= (int)numSeqStart.Maximum)
                numSeqStart.Value = cfg.StartNum;
            if (cfg.EndNum >= (int)numSeqEnd.Minimum && cfg.EndNum <= (int)numSeqEnd.Maximum)
                numSeqEnd.Value = cfg.EndNum;
            chkIncludeGender.Checked = cfg.IncludeGender;
            if (cfg.SeqTextHeightMm >= (double)numSeqHeight.Minimum && cfg.SeqTextHeightMm <= (double)numSeqHeight.Maximum)
                numSeqHeight.Value = (decimal)cfg.SeqTextHeightMm;
            if (cfg.SeqStretch >= (double)numSeqStretch.Minimum && cfg.SeqStretch <= (double)numSeqStretch.Maximum)
                numSeqStretch.Value = (decimal)cfg.SeqStretch;
            if (cfg.SeqCharGapMm >= (double)numSeqGap.Minimum && cfg.SeqCharGapMm <= (double)numSeqGap.Maximum)
                numSeqGap.Value = (decimal)cfg.SeqCharGapMm;
            if (cfg.SeqWidthScale >= (double)numSeqWidth.Minimum && cfg.SeqWidthScale <= (double)numSeqWidth.Maximum)
                numSeqWidth.Value = (decimal)cfg.SeqWidthScale;

            // Kabartma & Gömülme
            if (chkSoftG != null)
                chkSoftG.Checked = cfg.UseSoftG;
            if (cfg.EmbossMm >= (double)numEmboss.Minimum && cfg.EmbossMm <= (double)numEmboss.Maximum)
                numEmboss.Value = (decimal)cfg.EmbossMm;
            if (cfg.EmbedMm >= (double)numEmbed.Minimum && cfg.EmbedMm <= (double)numEmbed.Maximum)
                numEmbed.Value = (decimal)cfg.EmbedMm;
            if (numChamfer != null && cfg.OverhangChamferDeg >= (double)numChamfer.Minimum && cfg.OverhangChamferDeg <= (double)numChamfer.Maximum)
                numChamfer.Value = (decimal)Math.Round(cfg.OverhangChamferDeg);

            if (!string.IsNullOrEmpty(cfg.Material))
            {
                string matMatch = IsPlaPlusMaterial(cfg.Material) ? "PLA (3 Duvar)" : cfg.Material;
                int idx = cmbMaterial.FindStringExact(matMatch);
                if (idx >= 0) cmbMaterial.SelectedIndex = idx;
            }
            SetSelectedLayerHeight(cfg.SeqLayerHeight);

            if (rbSpeedSlow != null && rbSpeedFast != null)
            {
                if (string.Equals(cfg.SpeedProfile, "slow", StringComparison.OrdinalIgnoreCase))
                    rbSpeedSlow.Checked = true;
                else
                    rbSpeedFast.Checked = true;
            }

            SelectFontInCombo(cmbFontTop, cfg.FontTop);
            SelectFontInCombo(cmbFontBot, cfg.FontBot);
            SelectFontInCombo(cmbSeqFont, cfg.SeqFont);

            SetSelectedModelHeightMm(cfg.ModelHeightMm);

            if (!preserveColors && !string.IsNullOrEmpty(cfg.FlatBgColorHex))
            {
                try
                {
                    Color fBg = ColorTranslator.FromHtml(cfg.FlatBgColorHex);
                    Color fTxt = ColorTranslator.FromHtml(!string.IsNullOrEmpty(cfg.FlatTextColorHex) ? cfg.FlatTextColorHex : cfg.Color2Hex);
                    Color dBot = ColorTranslator.FromHtml(!string.IsNullOrEmpty(cfg.DualBotColorHex) ? cfg.DualBotColorHex : cfg.Color1Hex);
                    Color dTop = ColorTranslator.FromHtml(!string.IsNullOrEmpty(cfg.DualTopColorHex) ? cfg.DualTopColorHex : cfg.Color2Hex);
                    bool crossFlag = string.IsNullOrEmpty(cfg.DualTextColorHex) || string.Equals(cfg.DualTextColorHex, "CROSS", StringComparison.OrdinalIgnoreCase);
                    if (!crossFlag && string.Equals(cfg.DualTextColorHex, "#18181B", StringComparison.OrdinalIgnoreCase))
                    {
                        bool[] scChk; Color[] scCols; string[] scNames;
                        LoadPrinterSlotsData(out scChk, out scCols, out scNames);
                        bool hasBlackSlot = false;
                        for (int si = 0; si < scCols.Length; si++)
                        {
                            if (string.Equals(ColorToHex(scCols[si]), "#18181B", StringComparison.OrdinalIgnoreCase) ||
                                (scCols[si].R < 35 && scCols[si].G < 35 && scCols[si].B < 35))
                            {
                                hasBlackSlot = true;
                                break;
                            }
                        }
                        if (!hasBlackSlot) crossFlag = true;
                    }
                    Color dTxt = (!crossFlag && !string.IsNullOrEmpty(cfg.DualTextColorHex)) ? ColorTranslator.FromHtml(cfg.DualTextColorHex) : ColorTranslator.FromHtml(cfg.Color2Hex);
                    isDualTextCross = crossFlag;
                    SetColors(fBg, fTxt, dBot, dTop, dTxt, true);
                }
                catch { }
            }
            else if (!preserveColors && !string.IsNullOrEmpty(cfg.Color1Hex) && !string.IsNullOrEmpty(cfg.Color2Hex))
            {
                try
                {
                    Color c1 = ColorTranslator.FromHtml(cfg.Color1Hex);
                    Color c2 = ColorTranslator.FromHtml(cfg.Color2Hex);
                    SetColors(c1, c2, c1, c2, c2, true);
                }
                catch { }
            }

            if (chkNoBrim != null) chkNoBrim.Checked = cfg.NoBrim || (!string.IsNullOrEmpty(cfg.Material) && cfg.Material.StartsWith("PETG", StringComparison.OrdinalIgnoreCase));
            UpdateHeightDependentUI();
        }

        private void SelectFontInCombo(ComboBox cmb, string fontName)
        {
            if (cmb == null || string.IsNullOrEmpty(fontName)) return;
            string clean = FontManager.CleanFontName(fontName);
            int selIdx = -1;
            for (int i = 0; i < cmb.Items.Count; i++)
            {
                string itm = cmb.Items[i].ToString();
                if (itm.Equals(fontName, StringComparison.OrdinalIgnoreCase) ||
                    FontManager.CleanFontName(itm).Equals(clean, StringComparison.OrdinalIgnoreCase))
                {
                    selIdx = i;
                    break;
                }
            }
            if (selIdx >= 0) cmb.SelectedIndex = selIdx;
            else
            {
                cmb.Items.Add(fontName);
                cmb.SelectedItem = fontName;
            }
        }

        private RingConfig GetCurrentConfig()
        {
            RingConfig cfg = new RingConfig();
            cfg.Mode = currentMode;
            cfg.TopText = txtTopText.Text.Trim();
            cfg.BotText = txtBotText.Text.Trim();
            cfg.FontTop = cmbFontTop.SelectedItem != null ? cmbFontTop.SelectedItem.ToString() : "Trebuchet MS";
            cfg.FontBot = cmbFontBot.SelectedItem != null ? cmbFontBot.SelectedItem.ToString() : "Trebuchet MS";
            cfg.TextHeightTopMm = (double)numTextHeightTop.Value;
            cfg.StretchTop = numStretchTop != null ? (double)numStretchTop.Value : 100.0;
            cfg.CharGapTopMm = (double)numCharGapTop.Value;
            cfg.WidthScaleTop = (double)numWidthScaleTop.Value;
            cfg.TextHeightBotMm = (double)numTextHeightBot.Value;
            cfg.StretchBot = numStretchBot != null ? (double)numStretchBot.Value : 100.0;
            cfg.CharGapBotMm = (double)numCharGapBot.Value;
            cfg.WidthScaleBot = (double)numWidthScaleBot.Value;

            cfg.StartNum = (int)numSeqStart.Value;
            cfg.EndNum = (int)numSeqEnd.Value;
            cfg.IncludeGender = chkIncludeGender.Checked;
            cfg.SeqFont = cmbSeqFont != null && cmbSeqFont.SelectedItem != null ? cmbSeqFont.SelectedItem.ToString() : "Trebuchet MS";
            cfg.SeqTextHeightMm = (double)numSeqHeight.Value;
            cfg.SeqStretch = (double)numSeqStretch.Value;
            cfg.SeqCharGapMm = (double)numSeqGap.Value;
            cfg.SeqWidthScale = (double)numSeqWidth.Value;
            cfg.SeqLayerHeight = GetSelectedLayerHeight();

            cfg.EmbossMm = (double)numEmboss.Value;
            cfg.EmbedMm = (double)numEmbed.Value;
            if (numChamfer != null) cfg.OverhangChamferDeg = (double)numChamfer.Value;
            cfg.ModelHeightMm = GetSelectedModelHeightMm();
            cfg.UseSoftG = (chkSoftG != null && chkSoftG.Checked);
            cfg.Material = cmbMaterial.SelectedItem != null ? cmbMaterial.SelectedItem.ToString() : "PLA";
            cfg.NoBrim = (chkNoBrim != null && chkNoBrim.Checked);
            cfg.SpeedProfile = (rbSpeedSlow != null && rbSpeedSlow.Checked) ? "slow" : "fast";
            cfg.Color1Hex = ColorToHex(dualBotColor);
            cfg.Color2Hex = ColorToHex(dualTopColor);
            cfg.FlatBgColorHex = ColorToHex(flatBgColor);
            cfg.FlatTextColorHex = ColorToHex(flatTextColor);
            cfg.DualBotColorHex = ColorToHex(dualBotColor);
            cfg.DualTopColorHex = ColorToHex(dualTopColor);
            cfg.DualTextColorHex = isDualTextCross ? "CROSS" : ColorToHex(dualTextColor);
            cfg.CreatedDate = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss");
            return cfg;
        }

        private double GetSelectedLayerHeight()
        {
            if (cmbLayerHeight == null || cmbLayerHeight.SelectedItem == null) return 0.12;
            string s = cmbLayerHeight.SelectedItem.ToString();
            if (s.StartsWith("0.16")) return 0.16;
            if (s.StartsWith("0.20")) return 0.20;
            return 0.12;
        }

        private void SetSelectedLayerHeight(double lh)
        {
            if (cmbLayerHeight == null || cmbLayerHeight.Items.Count < 3) return;
            if (lh >= 0.18) cmbLayerHeight.SelectedIndex = 2;
            else if (lh >= 0.14) cmbLayerHeight.SelectedIndex = 1;
            else cmbLayerHeight.SelectedIndex = 0;
        }

        private void SaveLastSettings()
        {
            try
            {
                string path = Path.Combine(GetUserSettingsDir(), "last_settings.json");
                RingConfig cfg = GetCurrentConfig();
                File.WriteAllText(path, cfg.ToJson(), Encoding.UTF8);
            }
            catch { }
        }

        private void LoadLastSettings()
        {
            try
            {
                string path = Path.Combine(GetUserSettingsDir(), "last_settings.json");
                if (File.Exists(path))
                {
                    string json = File.ReadAllText(path, Encoding.UTF8);
                    RingConfig cfg = RingConfig.FromJson(json);
                    ApplyConfigToUI(cfg);
                }
            }
            catch { }
        }
    }

    [System.Runtime.InteropServices.DllImport("shcore.dll")]
    private static extern int SetProcessDpiAwareness(int value);

    // ==========================================
    // 9. WINDOWS FORMS APPLICATION ENTRY POINT
    // ==========================================
    [STAThread]
    public static void Main(string[] args)
    {
        try { SetProcessDpiAwareness(0); } catch { }
        if (args != null && args.Length > 0 && args[0] == "--cli")
        {
            string top = "BEKİR ATLI";
            string bot = "0538 368 47 43";
            string cliExeDir = Path.GetDirectoryName(Application.ExecutablePath);
            if (string.IsNullOrEmpty(cliExeDir)) cliExeDir = AppDomain.CurrentDomain.BaseDirectory;
            string bak = GetDefaultBakPath("BOS_KLIPS_9MM.3mf.bak");
            string outP = Path.Combine(cliExeDir, "BEKİR ATLI Klips.3mf");
            double emboss = 0.20;
            double embed = 0.60;
            string fontTop = "Bahnschrift";
            string fontBot = "Bahnschrift";
            double textHTop = 3.50;
            double textHBot = 3.50;
            double gapTop = 0.0;
            double gapBot = 0.0;
            double scaleTop = 0.0;
            double scaleBot = 0.0;
            string material = "PLA";
            string c1 = "#1A4FD8";
            string c2 = "#FFFFFF";
            string flatBgHex = null;
            string flatTextHex = null;
            string dualTextHex = null;
            double modelHeightMm = 9.00;
            double stretchTop = 100.0;
            double stretchBot = 100.0;
            bool isMarka = false;
            string speed = "slow";
            bool useSoftG = true;

            bool isSeq = false;
            int seqStart = 1, seqEnd = 10;
            bool seqGender = true;
            double seqH = 7.00;
            double seqLayer = 0.12;
            for (int i = 1; i < args.Length; i++)
            {
                if (args[i] == "--top" && i + 1 < args.Length) top = args[++i];
                else if (args[i] == "--bot" && i + 1 < args.Length) bot = args[++i];
                else if (args[i] == "--bak" && i + 1 < args.Length) bak = args[++i];
                else if (args[i] == "--out" && i + 1 < args.Length) outP = args[++i];
                else if (args[i] == "--font" && i + 1 < args.Length) { fontTop = args[++i]; fontBot = fontTop; }
                else if (args[i] == "--height" && i + 1 < args.Length) { textHTop = double.Parse(args[++i], CultureInfo.InvariantCulture); textHBot = textHTop; }
                else if (args[i] == "--seq-height" && i + 1 < args.Length) seqH = double.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (args[i] == "--model-height" && i + 1 < args.Length) modelHeightMm = double.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (args[i] == "--emboss" && i + 1 < args.Length) emboss = double.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (args[i] == "--gap" && i + 1 < args.Length) { gapTop = double.Parse(args[++i], CultureInfo.InvariantCulture); gapBot = gapTop; }
                else if (args[i] == "--mat" && i + 1 < args.Length) material = args[++i];
                else if (args[i] == "--speed" && i + 1 < args.Length) speed = args[++i];
                else if (args[i] == "--layer" && i + 1 < args.Length) seqLayer = double.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (args[i] == "--c1" && i + 1 < args.Length) c1 = args[++i];
                else if (args[i] == "--c2" && i + 1 < args.Length) c2 = args[++i];
                else if (args[i] == "--flat-bg" && i + 1 < args.Length) flatBgHex = args[++i];
                else if (args[i] == "--flat-text" && i + 1 < args.Length) flatTextHex = args[++i];
                else if (args[i] == "--dual-bot" && i + 1 < args.Length) c1 = args[++i];
                else if (args[i] == "--dual-top" && i + 1 < args.Length) c2 = args[++i];
                else if (args[i] == "--dual-text" && i + 1 < args.Length) dualTextHex = args[++i];
                else if (args[i] == "--marka") isMarka = true;
                else if (args[i] == "--seq") isSeq = true;
                else if (args[i] == "--end" && i + 1 < args.Length) seqEnd = int.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (args[i] == "--chamfer" && i + 1 < args.Length) DefaultOverhangChamferDeg = double.Parse(args[++i], CultureInfo.InvariantCulture);
            }

            bool ok;
            if (isSeq)
            {
                Console.WriteLine("[CLI] Sıralı Başlatılıyor: " + seqStart + ".." + seqEnd);
                ok = ExecuteSequentialGeneration(bak, outP, seqStart, seqEnd, seqGender, seqH, emboss, embed,
                    fontTop, gapTop, scaleTop, s => Console.WriteLine(s), material, c1, c2, dualTextHex ?? "#FFFFFF", 100.0, speed, seqLayer,
                    false, null, modelHeightMm, flatBgHex, flatTextHex, dualTextHex);
            }
            else
            {
                Console.WriteLine("[CLI] Başlatılıyor: " + top + " / " + bot);
                ok = ExecuteGeneration(top, bot, bak, outP, emboss, embed, fontTop, fontBot,
                    textHTop, textHBot, gapTop, gapBot, scaleTop, scaleBot, s => Console.WriteLine(s),
                    material, c1, c2, stretchTop, stretchBot, isMarka, speed, useSoftG, false, false,
                    modelHeightMm, flatBgHex, flatTextHex, dualTextHex);
            }
            Console.WriteLine("[CLI] Sonuç: " + (ok ? "BAŞARILI" : "BAŞARISIZ"));
            return;
        }

        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new MainForm());
    }
}

