/// Event names referenced by paths and autos in the open project.
class ProjectEventRegistry {
  ProjectEventRegistry._();

  static final Set<String> events = <String>{};

  static void clear() => events.clear();
}
