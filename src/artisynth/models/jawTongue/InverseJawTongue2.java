
package artisynth.models.jawTongue;

import java.awt.Color;
import java.io.IOException;
import java.io.File;

import artisynth.core.femmodels.MuscleBundle;
import artisynth.core.femmodels.FemNode3d;
import artisynth.core.inverse.InverseManager;
import artisynth.core.inverse.InverseManager.ProbeID;
import artisynth.core.inverse.TargetPoint;
import artisynth.core.inverse.TrackingController;
import artisynth.core.probes.NumericInputProbe;
import artisynth.core.probes.NumericOutputProbe;
import artisynth.core.probes.TracingProbe;
import artisynth.core.util.ArtisynthPath;
import maspack.interpolation.Interpolation;
import maspack.render.RenderProps;

public class InverseJawTongue2 extends BadinJawHyoidTongue {

   public void build(String[] args) throws IOException {

      super.build(args);

      File workingDir = new File(
         ArtisynthPath.getSrcRelativePath(
            InverseJawTongue2.class, "inverseData"));

      if (!workingDir.exists()) {
         System.out.println(
            "Creating inverseData directory.");
         workingDir.mkdirs();
      }

      ArtisynthPath.setWorkingFolder(workingDir);

      TrackingController tcon =
         new TrackingController(myJawModel, "tcon");

      addController(tcon);

      MuscleBundle slBundle = null;

      for (MuscleBundle bundle : tongue.getMuscleBundles()) {

         if ("SL".equals(bundle.getName())) {
            slBundle = bundle;
            tcon.addExciter(slBundle);
            break;
         }
      }

      if (slBundle == null) {
         System.err.println(
            "Could not find SL muscle bundle");
         return;
      }

      FemNode3d probeNode = null;

      for (int i = tongue.getNodes().size() - 1; i >= 0; i--) {

         FemNode3d node = tongue.getNode(i);

         if (node.isDynamic()) {
            probeNode = node;
            break;
         }
      }

      if (probeNode == null) {
         System.err.println(
            "Could not find dynamic tongue node");
         return;
      }

      TargetPoint target = tcon.addPointTarget(probeNode);

      tcon.setL2Regularization(0.01);

      double startTime = 0.0;
      double stopTime = 0.1;

      double x0 = probeNode.getPosition().x;
      double y0 = probeNode.getPosition().y;
      double z0 = probeNode.getPosition().z;

      double displacement = 5.0;

      NumericInputProbe targetProbe =
         new NumericInputProbe(
            target, "position", startTime, stopTime);

      targetProbe.setName("tongue target positions");

      targetProbe.addData(
         new double[] {
            x0, y0, z0,
            x0 + displacement, y0, z0
         },
         stopTime);

      targetProbe.setInterpolationOrder(
         Interpolation.Order.Cubic);

      addInputProbe(targetProbe);

      NumericOutputProbe excitationProbe =
         InverseManager.createOutputProbe(
            tcon,
            ProbeID.COMPUTED_EXCITATIONS,
            null,
            startTime,
            stopTime,
            -1);

      excitationProbe.setName("tongue excitations");

      addOutputProbe(excitationProbe);

      NumericOutputProbe positionProbe =
         new NumericOutputProbe(
            probeNode,
            "position",
            null,
            0.001);

      positionProbe.setName("tongue node positions");

      positionProbe.setStartStopTimes(
         startTime,
         stopTime);

      addOutputProbe(positionProbe);

      TracingProbe targetTracing =
         addTracingProbe(
            target, "position", startTime, stopTime);

      targetTracing.setName("target tracing");

      RenderProps.setLineColor(
         targetTracing, Color.CYAN);

      TracingProbe sourceTracing =
         addTracingProbe(
            probeNode, "position", startTime, stopTime);

      sourceTracing.setName("source tracing");

      RenderProps.setLineColor(
         sourceTracing, Color.RED);

      tcon.setProbeDuration(stopTime);

      // Debug information
      System.out.println(
         "Working directory: " + workingDir.getAbsolutePath());
   }
}