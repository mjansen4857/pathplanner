import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/auto/pathplanner_auto.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/util/wpimath/math_util.dart';
import 'package:pathplanner/widgets/editor/info_card.dart';
import 'package:pathplanner/widgets/editor/tree_widgets/tree_card_node.dart';
import 'package:pathplanner/widgets/number_text_field.dart';
import 'package:undo/undo.dart';

/// Edits the field-relative pose where an auto begins.
class StartingPoseTree extends StatelessWidget {
  final PathPlannerAuto auto;
  final VoidCallback? onAutoChanged;
  final ChangeStack undoStack;
  final bool initiallyExpanded;

  const StartingPoseTree({
    super.key,
    required this.auto,
    required this.undoStack,
    this.onAutoChanged,
    this.initiallyExpanded = false,
  });

  @override
  Widget build(BuildContext context) {
    final pose = auto.startingPose;

    return TreeCardNode(
      title: Wrap(
        alignment: WrapAlignment.spaceBetween,
        crossAxisAlignment: WrapCrossAlignment.center,
        children: [
          const Text(
            'Starting Pose',
            style: TextStyle(fontSize: 14, fontWeight: FontWeight.w600),
          ),
          InfoCard(
            value:
                'X: ${pose.x.toStringAsFixed(2)} M, Y: ${pose.y.toStringAsFixed(2)} M, ${pose.rotation.degrees.toStringAsFixed(2)}\u00b0',
          ),
        ],
      ),
      leading: Icon(
        Icons.my_location_rounded,
        size: 19,
        color: Theme.of(context).colorScheme.primary,
      ),
      initiallyExpanded: initiallyExpanded,
      elevation: 0,
      children: [
        Padding(
          padding: const EdgeInsets.symmetric(horizontal: 6),
          child: Row(
            children: [
              Expanded(
                child: NumberTextField(
                  key: const ValueKey('autoStartingPoseX'),
                  initialValue: pose.x,
                  label: 'X Position (M)',
                  onSubmitted: (value) {
                    if (value != null && value.isFinite) {
                      _addChange(
                        Pose2d(
                          Translation2d(value, auto.startingPose.y),
                          auto.startingPose.rotation,
                        ),
                      );
                    }
                  },
                ),
              ),
              const SizedBox(width: 8),
              Expanded(
                child: NumberTextField(
                  key: const ValueKey('autoStartingPoseY'),
                  initialValue: pose.y,
                  label: 'Y Position (M)',
                  onSubmitted: (value) {
                    if (value != null && value.isFinite) {
                      _addChange(
                        Pose2d(
                          Translation2d(auto.startingPose.x, value),
                          auto.startingPose.rotation,
                        ),
                      );
                    }
                  },
                ),
              ),
              const SizedBox(width: 8),
              Expanded(
                child: NumberTextField(
                  key: const ValueKey('autoStartingPoseHeading'),
                  initialValue: pose.rotation.degrees,
                  label: 'Heading (Deg)',
                  arrowKeyIncrement: 1,
                  onSubmitted: (value) {
                    if (value != null && value.isFinite) {
                      _addChange(
                        Pose2d(
                          auto.startingPose.translation,
                          Rotation2d.fromDegrees(
                            MathUtil.inputModulus(value, -180, 180),
                          ),
                        ),
                      );
                    }
                  },
                ),
              ),
            ],
          ),
        ),
      ],
    );
  }

  void _addChange(Pose2d newPose) {
    final oldValue = _StartingPoseState(
      auto.startingPose,
      auto.startingPoseInitialized,
    );

    undoStack.add(
      Change<_StartingPoseState>(
        oldValue,
        () {
          auto.setStartingPose(newPose);
          onAutoChanged?.call();
        },
        (previous) {
          auto.setStartingPose(previous.pose);
          auto.startingPoseInitialized = previous.initialized;
          onAutoChanged?.call();
        },
      ),
    );
  }
}

class _StartingPoseState {
  final Pose2d pose;
  final bool initialized;

  const _StartingPoseState(this.pose, this.initialized);
}
