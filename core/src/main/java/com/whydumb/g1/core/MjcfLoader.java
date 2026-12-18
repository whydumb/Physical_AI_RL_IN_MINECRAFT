package com.whydumb.g1.core;

import java.io.IOException;
import java.io.InputStream;
import java.util.HashMap;
import java.util.Map;
import javax.xml.parsers.DocumentBuilderFactory;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;

/**
 * Unitree가 배포한 G1 MJCF(g1_12dof.xml)를 읽는다. 이 파일에 쓰인 기능만 다룬다:
 * body/inertial/joint/geom(sphere, mesh), default의 joint 값, mesh 자산, actuatorfrcrange.
 */
public final class MjcfLoader {
    private MjcfLoader() {}

    public static RobotModel load(InputStream in) throws IOException {
        try {
            DocumentBuilderFactory f = DocumentBuilderFactory.newInstance();
            f.setFeature("http://apache.org/xml/features/disallow-doctype-decl", true);
            f.setExpandEntityReferences(false);
            Document doc = f.newDocumentBuilder().parse(in);
            Element root = doc.getDocumentElement();

            Element compiler = child(root, "compiler");
            if (compiler != null && "degree".equals(compiler.getAttribute("angle"))) {
                throw new IOException("angle=\"degree\" MJCF는 지원하지 않습니다");
            }

            RobotModel.Joint defaults = new RobotModel.Joint();
            Element def = child(root, "default");
            if (def != null) {
                Element dj = child(def, "joint");
                if (dj != null) {
                    defaults.damping = num(dj, "damping", 0);
                    defaults.armature = num(dj, "armature", 0);
                    defaults.frictionLoss = num(dj, "frictionloss", 0);
                }
            }

            Map<String, String> meshFiles = new HashMap<>();
            Element asset = child(root, "asset");
            if (asset != null) {
                for (Element m : children(asset, "mesh")) {
                    meshFiles.put(m.getAttribute("name"), m.getAttribute("file"));
                }
            }

            RobotModel model = new RobotModel();
            Element world = child(root, "worldbody");
            if (world == null) throw new IOException("worldbody가 없습니다");
            for (Element b : children(world, "body")) {
                readBody(model, b, -1, defaults, meshFiles);
            }
            return model;
        } catch (IOException e) {
            throw e;
        } catch (Exception e) {
            throw new IOException("MJCF를 읽지 못했습니다: " + e.getMessage(), e);
        }
    }

    private static void readBody(RobotModel model, Element el, int parent,
                                 RobotModel.Joint defaults, Map<String, String> meshFiles) {
        RobotModel.Body body = new RobotModel.Body();
        body.name = el.getAttribute("name");
        body.parent = parent;
        body.pos = vec(el, "pos", new double[] {0, 0, 0});
        body.quat = vec(el, "quat", new double[] {1, 0, 0, 0});

        Element inertial = child(el, "inertial");
        if (inertial != null) {
            body.mass = num(inertial, "mass", 0);
            body.inertialPos = vec(inertial, "pos", new double[] {0, 0, 0});
            body.inertialQuat = vec(inertial, "quat", new double[] {1, 0, 0, 0});
            body.diagInertia = vec(inertial, "diaginertia", new double[] {0, 0, 0});
        }

        Element joint = child(el, "joint");
        if (joint != null && !"free".equals(joint.getAttribute("type"))) {
            RobotModel.Joint j = new RobotModel.Joint();
            j.name = joint.getAttribute("name");
            j.axis = vec(joint, "axis", new double[] {0, 0, 1});
            double[] range = vec(joint, "range", null);
            if (range != null) {
                j.lower = range[0];
                j.upper = range[1];
            }
            double[] frc = vec(joint, "actuatorfrcrange", null);
            if (frc != null) j.maxTorque = Math.max(Math.abs(frc[0]), Math.abs(frc[1]));
            j.damping = num(joint, "damping", defaults.damping);
            j.armature = num(joint, "armature", defaults.armature);
            j.frictionLoss = num(joint, "frictionloss", defaults.frictionLoss);
            body.joint = j;
        }

        for (Element g : children(el, "geom")) {
            String type = g.hasAttribute("type") ? g.getAttribute("type") : "sphere";
            boolean collides = !"0".equals(g.getAttribute("contype")) || !"0".equals(g.getAttribute("conaffinity"));
            if ("sphere".equals(type) && collides) {
                RobotModel.Sphere s = new RobotModel.Sphere();
                s.radius = vec(g, "size", new double[] {0.005})[0];
                s.pos = vec(g, "pos", new double[] {0, 0, 0});
                body.contactSpheres.add(s);
            } else if ("mesh".equals(type) && !collides) {
                // contype=0, conaffinity=0인 mesh는 보이기 전용(group 1)이다.
                RobotModel.Visual v = new RobotModel.Visual();
                v.mesh = g.getAttribute("mesh");
                v.file = meshFiles.getOrDefault(v.mesh, v.mesh + ".STL");
                v.pos = vec(g, "pos", new double[] {0, 0, 0});
                v.quat = vec(g, "quat", new double[] {1, 0, 0, 0});
                double[] rgba = vec(g, "rgba", new double[] {0.7, 0.7, 0.7, 1});
                v.rgba = new float[] {(float) rgba[0], (float) rgba[1], (float) rgba[2], (float) rgba[3]};
                body.visuals.add(v);
            }
        }

        int index = model.bodies.size();
        model.bodies.add(body);
        if (body.joint != null) model.jointBodies.add(index);
        for (Element c : children(el, "body")) {
            readBody(model, c, index, defaults, meshFiles);
        }
    }

    private static Element child(Element parent, String tag) {
        for (Node n = parent.getFirstChild(); n != null; n = n.getNextSibling()) {
            if (n instanceof Element e && e.getTagName().equals(tag)) return e;
        }
        return null;
    }

    private static Iterable<Element> children(Element parent, String tag) {
        java.util.List<Element> out = new java.util.ArrayList<>();
        for (Node n = parent.getFirstChild(); n != null; n = n.getNextSibling()) {
            if (n instanceof Element e && e.getTagName().equals(tag)) out.add(e);
        }
        return out;
    }

    private static double num(Element e, String attr, double fallback) {
        if (!e.hasAttribute(attr)) return fallback;
        return Double.parseDouble(e.getAttribute(attr).trim());
    }

    private static double[] vec(Element e, String attr, double[] fallback) {
        if (!e.hasAttribute(attr)) return fallback;
        String[] parts = e.getAttribute(attr).trim().split("\\s+");
        double[] out = new double[parts.length];
        for (int i = 0; i < parts.length; i++) out[i] = Double.parseDouble(parts[i]);
        return out;
    }
}
