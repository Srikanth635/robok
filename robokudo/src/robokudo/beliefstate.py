import uuid
from typing import Union

from robokudo_gebs.beliefstate.obj import TranslationComparator, ClassnameComparator, SizeComparator, \
    HistogramComparator, AdditionalDataComparator, SemanticColorComparator, RoiComparator


class BSEntry:
    def __init__(self):
        self.uuid: uuid.UUID = uuid.uuid4()
        self.data: dict = dict()

    def add_data(self, key, value):
        self.data[key] = value

    def has_data(self, key):
        return key in self.data

    def merge(self, other_entry: "BSEntry"):
        self.data.update(other_entry.data)


class AddObjectDiff:
    def __init__(self, new_object: BSEntry):
        self.old_object = None
        self.new_object = new_object
        self.added_fields = set(self.new_object.data.keys())


class UpdateObjectDiff:
    def __init__(self, old_object: BSEntry, new_object: BSEntry):
        self.old_object = old_object
        self.new_object = new_object

        new_object_fields = set(new_object.data.keys())
        old_object_fields = set(old_object.data.keys())

        common_fields = new_object_fields & old_object_fields

        # Fields in new_object that are not in old_object
        self.added_fields = new_object_fields - old_object_fields

        # Fields in old_object that are not in new_object
        self.removed_fields = old_object_fields - new_object_fields

        # Fields that are both in new_object and old_object but have changed values
        # self.updated_fields = set(
        #     [key for key in common_fields if self.old_object.data[key] != self.new_object.data[key]])
        self.updated_fields = common_fields - self.added_fields - self.removed_fields

        # Fields that are both in new_object and old_object and have not changed
        # self.unchanged_fields = common_fields - self.updated_fields


class RemoveObjectDiff:
    def __init__(self, old_object: BSEntry) -> None:
        self.old_object = old_object
        self.new_object = None
        self.removed_fields = set(self.old_object.data.keys())


class BeliefState:
    def __init__(self) -> None:
        self.bs_entries: dict[uuid.UUID, BSEntry] = {}  # Map of uid to BSEntry

        self.comparators = {
            "translation_vector": TranslationComparator(weight=1.0, max_distance=0.5),
            "class": ClassnameComparator(weight=0.4),
            "size": SizeComparator(weight=0.2),
            "color_histogram": HistogramComparator(weight=0.3),
            "semantic_color": SemanticColorComparator(weight=0.2),
            "roi": RoiComparator(weight=0)
        }

    def add_entry(self, entry: BSEntry) -> None:
        self.bs_entries[entry.uuid] = entry

    def get_entry_by_uuid(self, entry_uuid: uuid.UUID) -> BSEntry:
        return self.bs_entries[entry_uuid]

    def compute_diffs(self, other_belief_state: "BeliefState") -> list[
        Union[AddObjectDiff, UpdateObjectDiff, RemoveObjectDiff]]:
        diffs = list()

        # Search for matching entries in old BeliefState
        for new_entry in other_belief_state.bs_entries.values():
            best_old_entry = None
            best_confidence = -float('inf')

            updated_entries = set()
            new_entry_keys = set(new_entry.data.keys())
            for old_entry in self.bs_entries.values():
                if old_entry.uuid in updated_entries:
                    # Don't update an entry twice
                    continue

                total_similarity = 0
                total_weight = 0

                comparable_data = new_entry_keys & set(old_entry.data.keys())
                if len(comparable_data) == 0:  # TODO: Weigh in data that is only present for one but not the other?
                    continue

                for key in comparable_data:
                    comparator = self.comparators.get(key, AdditionalDataComparator(1.0))
                    similarity = comparator.compute_similarity(old_entry.data[key], new_entry.data[key])

                    total_similarity += comparator.weight * similarity
                    total_weight += comparator.weight

                confidence = total_similarity / total_weight

                if confidence >= 0.75 and confidence > best_confidence:
                    best_confidence = confidence
                    best_old_entry = old_entry

            if best_old_entry is None or best_confidence < 0.75:
                print(f"add {new_entry.uuid}, confidence: {best_confidence}")
                # Object has to be added -> Simply add new_entry
                diffs.append(AddObjectDiff(
                    new_object=new_entry,
                ))
            else:
                print(f"update {best_old_entry.uuid} with {new_entry.uuid}, confidence: {best_confidence}")
                # Object has to be updated or nothing has to happen
                # Update -> best_object has to be updated with data of new_entry
                updated_entries.add(best_old_entry.uuid)
                diffs.append(UpdateObjectDiff(
                    old_object=best_old_entry,
                    new_object=new_entry,
                ))
        return diffs

    def apply_diffs(self, diffs: list) -> None:
        for diff in diffs:
            if type(diff) is AddObjectDiff:
                self.add_entry(diff.new_object)
            elif type(diff) is UpdateObjectDiff:
                entry = self.get_entry_by_uuid(diff.old_object.uuid)
                for key in diff.added_fields:
                    entry.data[key] = diff.new_object[key]
                for key in diff.removed_fields:
                    del entry.data[key]
                for key in diff.updated_fields:
                    entry.data[key] = diff.new_object.data[key]
            elif type(diff) is RemoveObjectDiff:
                del self.bs_entries[diff.old_object.uuid]
            else:
                raise ValueError(f"Unexpected type: {type(diff)}")
